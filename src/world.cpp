#include <actuator.hpp>
#include <logger.hpp>
#include <algorithm>
#include <sensor.hpp>

// Use monotonic intervals for pacing and checked conversions for stop times.
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <utility>
#include <signal.h>

namespace javelin {

// Save the policy now but start the timer only when spin begins, so setup
// time never creates a backlog of physics steps.
World::World(RunMode mode) : mMode(mode)
{
	mLogger = new TelemetryLogger();
	mLoop = new neutron::Loop();
	// The timer wakes the shared loop. The scheduler decides how many ticks
	// are due.
	mTimer = new neutron::Timer(mLoop, this);
}

World::~World()
{
	// Models may outlive the loop that handles their FIFO events.
	for (auto *model : mModels) {
		model->mActuator.reset();
		model->mParentWorld = nullptr;
		model->mLogger = nullptr;
	}
	// Drain telemetry before releasing the timer and its backing loop.
	delete mLogger;
	delete mTimer;
	delete mLoop;
}

void World::sigHandler(int signum)
{
	// Only an active run owns the signal target. Wake the loop as well as
	// clearing the flag so an idle controller wait can terminate.
	if (!sInstance)
		return;
	sInstance->mRunning = false;
	sInstance->mLoop->wakeup();
}

bool World::insertModel(Model *model, const std::string &actuatorPath)
{
	if (!model || model->mParentWorld)
		return false;

	std::unique_ptr<POCActuator> actuator;
	if (!actuatorPath.empty())
		actuator = std::make_unique<POCActuator>(*model, *mLoop, actuatorPath);
	mModels.push_back(model);
	model->mActuator = std::move(actuator);
	model->setWorld(this);
	model->setLogger(mLogger);
	return true;
}

void World::removeModel(Model *model)
{
	auto it = std::find(mModels.begin(), mModels.end(), model);
	if (it != mModels.end())
		mModels.erase(it);
}

// Convert the completed step count once per query to avoid clock drift.
double World::getSimTime() const
{
	return double(mTick) / kSimulationFrequencyHz;
}

void World::updateForces(Model *model)
{
	if (model->mActuator)
		model->mActuator->apply();
}

bool World::step()
{
	for (auto *modelPtr : mModels) {
		if (!modelPtr->isStatic()) {
			updateForces(modelPtr);
			modelPtr->preUpdate();
			modelPtr->update();
			modelPtr->postUpdate();
		}
	}
	// Advance the clock only after all models have observed the same tick.
	++mTick;
	return true;
}

bool World::spin()
{
	// Use the common runner for unlimited runs so they also flush and
	// report timing.
	return run(UINT64_MAX);
}

// Treat the bound as an absolute simulation time across repeated calls.
bool World::spin(double ts)
{
	// Absolute simulation time. Stop at the first tick reaching ts.
	double ticks = ts * kSimulationFrequencyHz;
	// Validate before converting to an unsigned tick count to prevent
	// wraparound.
	if (!std::isfinite(ticks) || ticks < 0 || ticks >= double(UINT64_MAX))
		throw std::invalid_argument("Invalid simulation end time");
	// Tolerate a one-ULP rounding error at an integral tick boundary.
	return run(static_cast<uint64_t>(std::ceil(std::nextafter(ticks, 0.0))));
}

// Wall-clock corrections must never move a physics deadline backward.
using Clock = std::chrono::steady_clock;
using Microseconds = std::chrono::duration<double, std::micro>;

// Measure one complete step including sensors and telemetry submission.
// Waiting for the timer or controller is measured separately in the run time.
void World::timedStep()
{
	const auto before = Clock::now();
	step();
	const double cost = Microseconds(Clock::now() - before).count();
	mTiming.maxStepUs = std::max(mTiming.maxStepUs, cost);
}

// A reply contains only a wrench. Without a model ID the scheduler needs
// one unambiguous IMU and actuator pair on the same active body.
bool World::runLockstep(uint64_t endTick)
{
	ImuSensor *imu = nullptr;
	POCActuator *actuator = nullptr;
	// Skip models that cannot receive a command or produce a new sample.
	for (auto *model : mModels) {
		if (!model->mActuator || model->isStatic())
			continue;
		// Only a FIFO-backed IMU can notify an external controller.
		for (auto *sensor : model->mSensors) {
			auto *candidate = dynamic_cast<ImuSensor *>(sensor);
			if (!candidate || candidate->mFifo < 0)
				continue;
			// Multiple candidate pairs make controller replies
			// ambiguous.
			if (imu)
				throw std::logic_error("Lockstep requires one IMU/actuator pair");
			imu = candidate;
			actuator = model->mActuator.get();
		}
	}
	// Detect an impossible handshake before entering a blocking wait.
	if (!imu)
		throw std::logic_error("Missing lockstep IMU/actuator FIFO pair");
	// Consume one valid reply per sample and fail if its request cannot be
	// sent.
	actuator->mLockstep = true;
	imu->mLockstep = true;
	// The IMU belongs to the model and can outlive this run. Restore its
	// normal overflow behavior on both return and exception.
	struct ResetMode {
		bool &lockstep;
		~ResetMode()
		{
			lockstep = false;
		}
	} reset{imu->mLockstep};
	// Test the bound before waiting so the last sample needs no extra
	// reply.
	while (mRunning && mTick < endTick) {
		// Keep the barrier across consecutive spin() calls. Only a
		// complete finite wrench releases it, never a partial read.
		if (mAwaitingCommand) {
			// A wakeup may mean a signal or a partial read. Only an
			// advance
			// in the valid command count allows another physics
			// step.
			const auto previous = actuator->mCommands;
			if (mLoop->spin())
				return false;
			mAwaitingCommand = previous == actuator->mCommands;
			continue;
		}
		// Detect a sample from the sensor itself so any configured IMU
		// rate works.
		const auto samples = imu->mSamples;
		timedStep();
		mAwaitingCommand = imu->mSamples != samples;
	}
	return true;
}

// Real-time and free-running modes share I/O polling and fixed physics steps.
bool World::runContinuous(uint64_t endTick)
{
	using namespace std::chrono;
	// Use an integer period for scheduling. The log also needs an exact
	// whole number of microseconds per simulation tick.
	constexpr auto periodNs = nanoseconds(1000000000 / kSimulationFrequencyHz);
	static_assert(1000000 % kSimulationFrequencyHz == 0);
	// Limit consecutive updates so a backlog cannot starve the actuator
	// FIFO.
	constexpr uint64_t batchLimit = 8;
	// Anchor each run to its initial tick and wall time. This excludes time
	// spent idle between two spin calls from the catch-up calculation.
	const auto first = mTick;
	const bool paced = mMode == RunMode::RealTime;
	const auto start = Clock::now();
	// Only paced runs need the 1 ms timer. Its callbacks can be coalesced.
	if (paced && mTimer->set(1, 1))
		throw std::runtime_error("Cannot start simulation timer");

	// Service pending input before each batch and stop promptly on
	// interruption.
	while (mRunning && mTick < endTick) {
		// A wakeup turns Neutron's blocking spin into an I/O poll.
		if (!paced)
			mLoop->wakeup();
		// Propagate a failed poll so the caller can stop using stale
		// input.
		if (mLoop->spin())
			return false;

		// Get the effective ticks that will be executed in this step
		uint64_t effectiveTicks = std::min(batchLimit, endTick - mTick);
		if (paced) {
			// Count elapsed periods from a fixed origin to recover
			// missed wakeups.
			// An early FIFO event can arrive before any physics
			// work is due.
			const uint64_t dueTicks = (Clock::now() - start) / periodNs;
			if (dueTicks <= mTick - first)
				continue;
			// Subtract completed ticks to keep the unfinished
			// backlog across batches.
			const uint64_t pendingTicks = dueTicks - (mTick - first);
			effectiveTicks = std::min(effectiveTicks, pendingTicks);
			// Service queued I/O between batches without losing
			// time.
			if (pendingTicks > effectiveTicks && mTick + effectiveTicks < endTick)
				mLoop->wakeup();
		}
		// Allow interruption between individual steps, including within
		// a catch-up batch.
		for (uint64_t i = 0; i < effectiveTicks && mRunning; ++i) {
			if (paced) {
				// The first step is due one period after the
				// start. Use absolute deadlines
				// so a late step cannot shift the schedule for
				// every later step.
				const auto deadline = start + periodNs * int64_t(mTick - first + 1);
				// Measure how late this step starts before
				// timing its execution.
				const auto late = Clock::now() - deadline;
				mTiming.maxLatenessUs =
					std::max(mTiming.maxLatenessUs, Microseconds(late).count());
				// A full period of delay means the next step is
				// already due.
				if (late >= periodNs)
					++mTiming.missedDeadlines;
			}
			// Keep the integration interval fixed even when several
			// steps are overdue.
			timedStep();
		}
	}
	return true;
}

// Share the signal lifecycle, performance counters and final flush across
// modes.
bool World::run(uint64_t endTick)
{
	// Reset metrics without resetting the simulated state or tick counter.
	mTiming = {};
	const uint64_t first = mTick;
	mRunning = true;
	// Route interrupts only to the active world and preserve prior
	// handlers.
	sInstance = this;
	auto oldInt = signal(SIGINT, &sigHandler);
	auto oldTerm = signal(SIGTERM, &sigHandler);
	// On every exit cancel pacing and restore the caller's signal handling.
	auto cleanup = [&] {
		mRunning = false;
		if (mMode == RunMode::RealTime)
			mTimer->clear();
		signal(SIGINT, oldInt);
		signal(SIGTERM, oldTerm);
		sInstance = nullptr;
	};

	// Include event and controller waits in throughput measurements.
	const auto start = Clock::now();
	bool ok;
	try {
		if (mMode == RunMode::Lockstep) {
			ok = runLockstep(endTick);
		} else {
			ok = runContinuous(endTick);
		}
	} catch (...) {
		// Restore timer and signal state before propagating the
		// original error.
		cleanup();
		throw;
	}
	cleanup();
	// Stop timing before the final flush so disk drain time does not
	// distort RTF.
	const double elapsed = std::chrono::duration<double>(Clock::now() - start).count();
	// Count only the steps performed by this call and guard against zero
	// elapsed time.
	mTiming.steps = mTick - first;
	if (elapsed > 0)
		mTiming.realTimeFactor = mTiming.steps / (elapsed * kSimulationFrequencyHz);
	// Ensure readers can inspect the completed log as soon as spin returns.
	mLogger->flush();
	return ok;
}
} // namespace javelin
