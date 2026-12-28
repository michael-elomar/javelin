#pragma once

#include <Eigen/Eigen>
#include <vector>
#include <csignal>
#include <string>
#include <neutron.hpp>
#include <javelin-cc/imu.pb.h>

namespace javelin {

inline constexpr int kSimulationFrequencyHz = 1000;

class Model;
class World;
class TelemetryEntry;
class TelemetryLogger;
class TelemetryReader;
class Sensor;
class ImuSensor;
class Actuator;
class POCActuator;

class Model {

private:
	Model(const double mass,
	      const Eigen::Matrix3d &inertia,
	      const std::string &name,
	      const Eigen::Vector3d &initPos,
	      const double theta);

	void setWorld(World *parentWorld);
	void setLogger(TelemetryLogger *logger);
	void logTelemetry();
	// Reuse the model's encoding buffer instead of allocating one per tick.
	std::string mSnapshot;

public:
	~Model();
	static Model *create(const double mass,
			     const Eigen::Matrix3d &inertia,
			     const std::string &name,
			     const Eigen::Vector3d &initPos,
			     const double theta);

	/* expressed in world inertial frame */
	void addWorldForce(const Eigen::Vector3d &force);
	void addWorldForceAtPoint(const Eigen::Vector3d &force, const Eigen::Vector3d &point);
	void addWorldTorque(const Eigen::Vector3d &torque);

	/* expressed in relative body frame attached to model */
	void addRelativeForce(const Eigen::Vector3d &force);
	void addRelativeForceAtPoint(const Eigen::Vector3d &force, const Eigen::Vector3d &point);
	void addRelativeTorque(const Eigen::Vector3d &torque);

	// The model takes ownership of the sensor.
	void addSensor(Sensor *sensor);

	// set attitude quaternion with respect to inertial world frame
	void setAttitude(const Eigen::Vector4d &attitudeQuat);
	void setWorldPos(const Eigen::Vector3d &worldPos);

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
	std::unique_ptr<POCActuator> mActuator;
	World *mParentWorld{nullptr};
	TelemetryLogger *mLogger;

	bool mIsStatic{false};
};

// The mode controls when the simulation advances. All modes use the same fixed
// step.
enum class RunMode { RealTime, FreeRunning, Lockstep };

// Each spin call measures its own work, even when resuming an existing world.
struct TimingStats {
	uint64_t steps{0};
	// Count steps that begin at least one full period after their scheduled
	// start.
	uint64_t missedDeadlines{0};
	// Separate scheduling delay from the cost of advancing the model.
	double maxLatenessUs{0};
	double maxStepUs{0};
	// Divide simulated seconds by elapsed wall seconds, including
	// controller waits.
	double realTimeFactor{0};
};

// World handles timer wakeups directly so missed callbacks need no separate
// handler.
class World : private neutron::Timer::Handler {
public:
	// Keep the original real-time behavior for callers that omit the mode.
	explicit World(RunMode mode = RunMode::RealTime);
	~World();

	static void sigHandler(int signum);

	bool insertModel(Model *model, const std::string &actuatorPath = "");
	// Convert ticks to seconds for consumers that need physical time.
	double getSimTime() const;
	// Expose the exact integer clock for telemetry and sensor scheduling.
	uint64_t tick() const
	{
		return mTick;
	}
	// Return the last run's statistics without copying them.
	const TimingStats &timing() const
	{
		return mTiming;
	}

	void updateForces(Model *model);
	bool step();

	bool spin();
	bool spin(double ts);

private:
	friend class Model;
	void removeModel(Model *model);

	neutron::Loop *mLoop;
	neutron::Timer *mTimer;
	// The timer only wakes the event loop. Elapsed time determines work.
	void processTimer() override {}
	// Both runners use an absolute stopping tick and the same step
	// instrumentation.
	bool run(uint64_t endTick);
	bool runLockstep(uint64_t endTick);
	bool runContinuous(uint64_t endTick);
	void timedStep();
	// Preserve the pacing policy while resetting statistics for each run.
	RunMode mMode;
	TimingStats mTiming;
	// A bounded run may finish on an IMU sample. Resume by waiting for its
	// reply.
	bool mAwaitingCommand{false};

	TelemetryLogger *mLogger;
	std::vector<Model *> mModels;
	// Count completed updates to avoid accumulating floating-point time
	// errors.
	uint64_t mTick{0};

	// A stop signal can interrupt a wait or arrive between two catch-up
	// steps.
	volatile std::sig_atomic_t mRunning{0};
	inline static World *sInstance;
};

class QuadCopter : public Model {};

class Plane : public Model {};
} // namespace javelin
