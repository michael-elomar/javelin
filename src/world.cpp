#include "javelin.hpp"
#include <algorithm>
#include <iostream>
#include <utility>
#include <signal.h>

namespace javelin {

class SimTimerHandler : public neutron::Timer::Handler {
public:
	SimTimerHandler(World *world) : mWorld(world) {}
	virtual ~SimTimerHandler() override {}
	inline virtual void processTimer() override
	{
		mWorld->step();
	}

private:
	World *mWorld;
};

World::World()
{
	World::sInstance = this;

	mLogger = new TelemetryLogger();

	mLoop = new neutron::Loop();
	mHandler = new SimTimerHandler(this);
	mTimer = new neutron::Timer(mLoop, mHandler);
	mTimer->set(1, 1);
}

World::~World()
{
	// Models may outlive the loop that handles their FIFO events.
	for (auto *model : mModels) {
		model->mActuator.reset();
		model->mParentWorld = nullptr;
		model->mLogger = nullptr;
	}
	delete mLogger;
	delete mHandler;
	delete mTimer;
	delete mLoop;
}

void World::sigHandler(int signum)
{
	sInstance->mRunning = false;
	sInstance->mLoop->wakeup();
}

bool World::insertModel(Model *model, const std::string &actuatorPath)
{
	if (!model || model->mParentWorld)
		return false;

	std::unique_ptr<FifoActuator> actuator;
	if (!actuatorPath.empty())
		actuator = std::make_unique<FifoActuator>(
			*model, *mLoop, actuatorPath);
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

double World::getSimTime()
{
	return mSimTime;
}

void World::updateForces(Model *model)
{
	// model->addWorldForce({0, 0, 1});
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
	mSimTime += mTimeStep;
	return true;
}

bool World::spin()
{
	int ret = 0;

	signal(SIGINT, &sigHandler);
	signal(SIGTERM, &sigHandler);
	mRunning = true;

	while (mRunning) {
		ret = mLoop->spin();
		if (ret > 0) {
			std::cout << "Error processing neutron loop\n";
			return false;
		}
	}
	return false;
}

bool World::spin(double ts)
{
	int ret = 0;

	signal(SIGINT, &sigHandler);
	signal(SIGTERM, &sigHandler);
	mRunning = true;

	while (mSimTime <= ts && mRunning) {
		ret = mLoop->spin();
		if (ret > 0) {
			std::cout << "Simulation failed prematurely\n";
			return false;
		}
	}
	mRunning = false;
	return true;
}
} // namespace javelin
