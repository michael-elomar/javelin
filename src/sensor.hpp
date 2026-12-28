#pragma once

#include <Eigen/Eigen>
#include <string>
#include <neutron.hpp>
#include <javelin-cc/imu.pb.h>
#include <javelin.hpp>

namespace javelin {

class Sensor {
public:
	virtual ~Sensor();
	int frequencyHz() const
	{
		return mFrequencyHz;
	}

protected:
	explicit Sensor(int frequencyHz = kSimulationFrequencyHz);

	// pointer to the model that the sensor is attached to
	Model *mModel{nullptr};
	double mSampleTime{0.0}; // simulation seconds at the end of this step

	// function to capture the relevant data from the model
	virtual void sense() = 0;

private:
	void tick();

	const int mFrequencyHz;
	int mPhase{0};

	friend class Model;
};

class ImuSensor : public Sensor {
public:
	// An empty path disables FIFO output.
	explicit ImuSensor(int frequencyHz = 200, const std::string &fifoPath = "/tmp/imu0");
	~ImuSensor() override;
	ImuSensor(const ImuSensor &) = delete;
	ImuSensor &operator=(const ImuSensor &) = delete;

	// Holds the last sample between updates.
	const Imu &measurement() const;

protected:
	void sense() override;

private:
	// World watches the sample count to pause only when an IMU reading is
	// due.
	// In lockstep a lost reading would leave the controller waiting
	// indefinitely.
	friend class World;
	uint64_t mSamples{0};
	bool mLockstep{false};
	void writeSample();

	Imu mMeasurement;
	int mFifo{-1};
};
} // namespace javelin
