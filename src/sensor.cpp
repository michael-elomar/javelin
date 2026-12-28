#include <sensor.hpp>
#include <cerrno>
#include <fcntl.h>
#include <stdexcept>
#include <system_error>
#include <sys/stat.h>
#include <unistd.h>

namespace javelin {

Sensor::Sensor(int frequencyHz) : mFrequencyHz(frequencyHz)
{
	if (frequencyHz <= 0 || frequencyHz > kSimulationFrequencyHz)
		throw std::invalid_argument(
			"Sensor frequency must be positive "
			"and at most the simulation rate");
}

Sensor::~Sensor() = default;

void Sensor::tick()
{
	// World advances its clock after all models finish postUpdate().
	if (mModel->mParentWorld)
		// The measured state belongs to the end of this step, one tick
		// ahead
		// of the pre-update telemetry snapshot.
		mSampleTime = double(mModel->mParentWorld->tick() + 1) / kSimulationFrequencyHz;
	// Standalone models have no world clock, so keep their local time
	// advancing.
	else
		mSampleTime += mModel->mTimeStep;

	// One full sample spans kSimulationFrequencyHz phase units.
	// Keep the remainder when the sampling period is a fractional step.
	mPhase += mFrequencyHz;
	if (mPhase >= kSimulationFrequencyHz) {
		mPhase -= kSimulationFrequencyHz;
		sense();
	}
}

ImuSensor::ImuSensor(int frequencyHz, const std::string &fifoPath) : Sensor(frequencyHz)
{
	if (fifoPath.empty())
		return;

	const char *path = fifoPath.c_str();
	if (mkfifo(path, 0600) < 0 && errno != EEXIST)
		throw std::system_error(errno, std::generic_category(), fifoPath);

	// On Linux, keeping both ends open allows readers to come and go
	// without blocking startup or raising SIGPIPE on disconnect.
	int fd = open(path, O_RDWR | O_NONBLOCK | O_CLOEXEC | O_NOFOLLOW);
	if (fd < 0)
		throw std::system_error(errno, std::generic_category(), fifoPath);

	struct stat info;
	if (fstat(fd, &info) < 0 || !S_ISFIFO(info.st_mode)) {
		close(fd);
		throw std::runtime_error("Expected a FIFO at " + fifoPath);
	}
	mFifo = fd;
}

ImuSensor::~ImuSensor()
{
	if (mFifo >= 0)
		close(mFifo);
}

const Imu &ImuSensor::measurement() const
{
	return mMeasurement;
}

void ImuSensor::sense()
{
	const auto acc = mModel->LinearAcc();
	const auto gyro = mModel->AngularVel();

	mMeasurement.set_entity_name(mModel->name());
	mMeasurement.set_acc_x(acc.x());
	mMeasurement.set_acc_y(acc.y());
	mMeasurement.set_acc_z(acc.z());
	mMeasurement.set_gyro_x(gyro.x());
	mMeasurement.set_gyro_y(gyro.y());
	mMeasurement.set_gyro_z(gyro.z());

	if (mFifo >= 0)
		writeSample();
	// Count sampling events so lockstep follows the sensor's actual rate.
	++mSamples;
}

void ImuSensor::writeSample()
{
	// Binary record in native byte order, with temperature last.
	const float sample[] = {
		static_cast<float>(mSampleTime),
		static_cast<float>(mMeasurement.acc_x()),
		static_cast<float>(mMeasurement.acc_y()),
		static_cast<float>(mMeasurement.acc_z()),
		static_cast<float>(mMeasurement.gyro_x()),
		static_cast<float>(mMeasurement.gyro_y()),
		static_cast<float>(mMeasurement.gyro_z()),
		0.0f,
	};
	static_assert(sizeof(sample) == 32);

	// A single write below PIPE_BUF is atomic. Drop the whole sample
	// on overflow, except in lockstep where a lost sample would deadlock.
	ssize_t written;
	do {
		written = write(mFifo, sample, sizeof(sample));
	} while (written < 0 && errno == EINTR);
	// In lockstep, surface a full pipe immediately instead of waiting for
	// a reply to a measurement the controller could never receive.
	if (written < 0 && (errno != EAGAIN || mLockstep))
		throw std::system_error(errno, std::generic_category(), "Writing IMU sample");
}

} // namespace javelin
