#pragma once

#include <Eigen/Eigen>
#include <vector>
#include <fstream>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <neutron.hpp>
#include <javelin-cc/imu.pb.h>

namespace javelin {

inline constexpr int kSimulationFrequencyHz = 1000;

class Model;
class World;

class TelemetryLogger {
private:
	std::ofstream mLogFile;
	std::mutex mLogMutex;
	std::string mFilename;

	// Get current timestamp as microseconds since epoch (8B)
	uint64_t getCurrentTimestamp();

public:
	TelemetryLogger();
	TelemetryLogger(const std::string &filename);
	~TelemetryLogger();

	// Log a single field (binary format)
	void log(const std::string &field, double value);

	// Log multiple fields at once
	void log(const std::map<std::string, double> &fields);
};

struct TelemetryEntry {
	uint64_t timestamp; // Microseconds since epoch
	std::string field;  // Field name (e.g., "altitude")
	double value;       // Field value
};

class TelemetryReader {
public:
	// Constructor: Open a binary log file for reading
	TelemetryReader(const std::string &filename);
	~TelemetryReader();

	// Read all entries from the log file
	std::vector<TelemetryEntry> readAll();

	// Read entries one at a time (for streaming)
	bool readNext(TelemetryEntry &entry);

	// Reset the reader to the beginning of the file
	void reset();

private:
	std::ifstream logFile;
	std::string filename;

	// Helper: Read a single entry from the file
	bool readEntry(TelemetryEntry &entry);
};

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
	explicit ImuSensor(int frequencyHz = 200,
			   const std::string &fifoPath = "/tmp/imu0");
	~ImuSensor() override;
	ImuSensor(const ImuSensor &) = delete;
	ImuSensor &operator=(const ImuSensor &) = delete;

	// Holds the last sample between updates.
	const Imu &measurement() const;

protected:
	void sense() override;

private:
	void writeSample();

	Imu mMeasurement;
	int mFifo{-1};
};

class Actuator {
public:
	// [Fx, Fy, Fz, Tx, Ty, Tz] about the model's center of mass.
	using Wrench = Eigen::Matrix<double, 6, 1>;

	// The model must outlive the actuator.
	explicit Actuator(Model &model);
	virtual ~Actuator();

	// Accumulate a load for the current physics step.
	void applyWorldFrame(const Wrench &wrench);
	void applyBodyFrame(const Wrench &wrench);

	void applyWorldForce(const Eigen::Vector3d &force);
	void applyWorldTorque(const Eigen::Vector3d &torque);
	void applyBodyForce(const Eigen::Vector3d &force);
	void applyBodyTorque(const Eigen::Vector3d &torque);

private:
	Model &mModel;
};

class FifoActuator final : public Actuator, private neutron::Loop::Handler {
public:
	FifoActuator(Model &model, neutron::Loop &loop, const std::string &path);
	~FifoActuator() override;
	FifoActuator(const FifoActuator &) = delete;
	FifoActuator &operator=(const FifoActuator &) = delete;

	void apply();

private:
	void processEvent(int fd, uint32_t events) override;

	neutron::Loop &mLoop;
	int mFd;
	Wrench mCommand{Wrench::Zero()};
	float mPacket[6]{};
	size_t mReceived{0};
};

class Model {

private:
	Model(const double mass,
	      const Eigen::Matrix3d &inertia,
	      const std::string &name);
	void setWorld(World *parentWorld);
	void setLogger(TelemetryLogger *logger);
	void logTelemetry();

public:
	~Model();
	static Model *create(const double mass,
			     const Eigen::Matrix3d &inertia,
			     const std::string &name);

	/* expressed in world inertial frame */
	void addWorldForce(const Eigen::Vector3d &force);
	void addWorldForceAtPoint(const Eigen::Vector3d &force,
				  const Eigen::Vector3d &point);
	void addWorldTorque(const Eigen::Vector3d &torque);

	/* expressed in relative body frame attached to model */
	void addRelativeForce(const Eigen::Vector3d &force);
	void addRelativeForceAtPoint(const Eigen::Vector3d &force,
				     const Eigen::Vector3d &point);
	void addRelativeTorque(const Eigen::Vector3d &torque);

	// The model takes ownership of the sensor.
	void addSensor(Sensor *sensor);

	/* getters */
	const std::string &name() const
	{
		return mName;
	}
	Eigen::Vector3d LinearAcc();
	Eigen::Vector3d AngularVel();

	/* returns true if model is not meant for be moved */
	bool isStatic();

	void preUpdate();
	void update();
	void postUpdate();

	/* util transformations */
	Eigen::Vector3d toBodyFrame(const Eigen::Vector3d &vec);

	Eigen::Vector3d toInertialFrame(const Eigen::Vector3d &vec);

	friend class World;
	friend class Sensor;

private:
	/* Linear velocity expressed in body frame */
	Eigen::Vector3d mVel{0, 0, 0};

	/* Linear acceleration expressed in body frame */
	Eigen::Vector3d mAcc{0, 0, 0};

	/* anuglar velocity expressed in body frame */
	Eigen::Vector3d mAngularVel{0, 0, 0};

	/* angular acceleration expressed in body frame */
	Eigen::Vector3d mAngularAcc{0, 0, 0};

	/* position with respect to inertial frame */
	Eigen::Vector3d mWorldPos{0, 0, 0};

	/* World linear velocity */
	Eigen::Vector3d mWorldLinearVel{0, 0, 0};

	/* World linear acceleration */
	Eigen::Vector3d mWorldLinearAcc{0, 0, 0};

	/* quaternion representing attitude with respect to inertial frame */
	Eigen::Vector4d mWorldAttitudeQuaternion{1, 0, 0, 0};

	/* euler angles with respect to inertial frame */
	Eigen::Vector3d mWorldAttitude{0, 0, 0};

	/* World linear velocity */
	Eigen::Vector3d mWorldAngularVel{0, 0, 0};

	/* World linear velocity */
	Eigen::Vector3d mWorldAngularAcc{0, 0, 0};

	/* total external forces expressed in body frame */
	Eigen::Vector3d mTotalForce{0, 0, 0};

	/*total external torque expressed in body frame */
	Eigen::Vector3d mTotalTorque{0, 0, 0};

	Eigen::Matrix3d mRotateToBodyFrame = Eigen::Matrix3d::Identity();
	Eigen::Matrix3d mRotateToInertialFrame = Eigen::Matrix3d::Identity();

	Eigen::Matrix3d mMapAngularVelToEuler;

	const double mMass;
	const Eigen::Matrix3d mInertia;

	double mTimeStep{1.0 / kSimulationFrequencyHz};
	uint32_t id{0};
	const std::string mName;

	std::vector<Sensor *> mSensors;
	std::unique_ptr<FifoActuator> mActuator;
	World *mParentWorld{nullptr};
	TelemetryLogger *mLogger;

	bool mIsStatic{false};
};

class World {
public:
	World();
	~World();

	static void sigHandler(int signum);

	bool insertModel(Model *model, const std::string &actuatorPath = "");
	double getSimTime();

	void updateForces(Model *model);
	bool step();

	bool spin();
	bool spin(double ts);

private:
	friend class Model;
	void removeModel(Model *model);

	neutron::Loop *mLoop;
	neutron::Timer *mTimer;
	neutron::Timer::Handler *mHandler;

	TelemetryLogger *mLogger;
	std::vector<Model *> mModels;
	double mTimeStep{1.0 / kSimulationFrequencyHz};
	double mSimTime{0.0};

	bool mRunning;
	inline static World *sInstance;
};

class QuadCopter : public Model {};

class Plane : public Model {};
} // namespace javelin
