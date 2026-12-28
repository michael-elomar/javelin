#include <sensor.hpp>
#include <logger.hpp>
#include <actuator.hpp>
#include <iostream>

namespace javelin {

static Eigen::Vector4d updateQuaternion(const Eigen::Vector3d &angularVel,
					const Eigen::Vector4d &quat,
					double timeStep)
{
	Eigen::Matrix4d updateMatrix{
		{0, -angularVel[0], -angularVel[1], -angularVel[2]},
		{angularVel[0], 0, angularVel[2], -angularVel[1]},
		{angularVel[1], -angularVel[2], 0, angularVel[0]},
		{angularVel[2], angularVel[1], -angularVel[0], 0},
	};
	return 0.5 * (updateMatrix * quat) * timeStep;
}

static Eigen::Vector3d worldAttitudeFromQuaternion(const Eigen::Vector4d &quat)
{

	double roll = std::atan2(2 * (quat[0] * quat[1] + quat[2] * quat[3]),
				 quat[0] * quat[0] + quat[3] * quat[3] - quat[1] * quat[1]
					 - quat[2] * quat[2]);
	double pitch = std::asin(2 * (quat[0] * quat[2] - quat[1] * quat[3]));
	double yaw = std::atan2(2 * (quat[0] * quat[3] + quat[1] * quat[2]),
				quat[0] * quat[0] + quat[1] * quat[1] - quat[2] * quat[2]
					- quat[3] * quat[3]);

	return Eigen::Vector3d{roll, pitch, yaw};
}

static Eigen::Vector4d worldAttitudeQuaternionFromPitch(const double theta)
{
	const Eigen::Matrix3d rotMatrix{{0, 1, 0},
					{std::cos(theta), 0, std::sin(theta)},
					{std::sin(theta), 0, -std::cos(theta)}};
	// Javelin stores the scalar first, while Eigen's coeffs() puts it last.
	const Eigen::Quaterniond q = Eigen::Quaterniond(rotMatrix).normalized();
	return Eigen::Vector4d{q.w(), q.x(), q.y(), q.z()};
}
static Eigen::Vector3d worldAttitudeFromPitch(const double theta)
{
	return worldAttitudeFromQuaternion(worldAttitudeQuaternionFromPitch(theta));
}

Model *Model::create(const double mass,
		     const Eigen::Matrix3d &inertia,
		     const std::string &name,
		     const Eigen::Vector3d &initPos,
		     const double theta)
{
	if (mass == 0.0) {
		std::cerr << "Mass cannot be 0" << std::endl;
		return nullptr;
	}

	if (inertia.determinant() == 0.0) {
		std::cerr << "Invalid inertia matrix: it must be invertible" << std::endl;
		return nullptr;
	}

	return new Model(mass, inertia, name, initPos, theta);
}

Model::Model(const double mass,
	     const Eigen::Matrix3d &inertia,
	     const std::string &name,
	     const Eigen::Vector3d &initPos,
	     const double theta)
	: mMass(mass), mInertia(inertia), mName(name), mWorldPos(initPos),
	  mWorldAttitude(worldAttitudeFromPitch(theta)),
	  mWorldAttitudeQuaternion(worldAttitudeQuaternionFromPitch(theta))
{
	mRotateToInertialFrame = Eigen::Matrix3d{{0, 1, 0},
						 {std::cos(theta), 0, std::sin(theta)},
						 {std::sin(theta), 0, -std::cos(theta)}};
	mRotateToBodyFrame = mRotateToInertialFrame.transpose();
}

Model::~Model()
{
	if (mParentWorld)
		mParentWorld->removeModel(this);

	for (auto sensor : mSensors)
		delete sensor;
}

void Model::setLogger(TelemetryLogger *logger)
{
	if (logger != nullptr)
		mLogger = logger;
}

void Model::setWorld(World *parentWorld)
{
	mParentWorld = parentWorld;
	/* sync time step between world and model */
}

// A single timestamp and queue submission keep all 25 fields aligned
// even when several overdue ticks execute back to back.
void Model::logTelemetry()
{
	// preUpdate records the state at the beginning of the step.
	const uint64_t timestamp =
		// Convert the integer step count to microseconds for log.bin.
		mParentWorld->tick() * (1000000 / kSimulationFrequencyHz);

	// Share this step's timestamp across all fields in the snapshot.
	auto log = [this, timestamp](const char *suffix, double value) {
		// Encode each field with the model name as its prefix.
		TelemetryLogger::append(mSnapshot, timestamp, mName + suffix, value);
	};

	// Record position along the world X axis.
	log(".world_position.x", mWorldPos[0]);
	// Record position along the world Y axis.
	log(".world_position.y", mWorldPos[1]);
	// Record position along the world Z axis.
	log(".world_position.z", mWorldPos[2]);

	// Record linear velocity along the world X axis.
	log(".world_vel.x", mWorldLinearVel[0]);
	// Record linear velocity along the world Y axis.
	log(".world_vel.y", mWorldLinearVel[1]);
	// Record linear velocity along the world Z axis.
	log(".world_vel.z", mWorldLinearVel[2]);

	// Record linear acceleration along the world X axis.
	log(".world_acc.x", mWorldLinearAcc[0]);
	// Record linear acceleration along the world Y axis.
	log(".world_acc.y", mWorldLinearAcc[1]);
	// Record linear acceleration along the world Z axis.
	log(".world_acc.z", mWorldLinearAcc[2]);

	// Record linear velocity along the body X axis.
	log(".body_vel.x", mVel[0]);
	// Record linear velocity along the body Y axis.
	log(".body_vel.y", mVel[1]);
	// Record linear velocity along the body Z axis.
	log(".body_vel.z", mVel[2]);

	// Record linear acceleration along the body X axis.
	log(".body_acc.x", mAcc[0]);
	// Record linear acceleration along the body Y axis.
	log(".body_acc.y", mAcc[1]);
	// Record linear acceleration along the body Z axis.
	log(".body_acc.z", mAcc[2]);

	// Record roll in radians relative to the world frame.
	log(".world_attitude.x", mWorldAttitude[0]);
	// Record pitch in radians relative to the world frame.
	log(".world_attitude.y", mWorldAttitude[1]);
	// Record yaw in radians relative to the world frame.
	log(".world_attitude.z", mWorldAttitude[2]);

	// Record angular velocity about the world X axis.
	log(".world_angular_vel.x", mWorldAngularVel[0]);
	// Record angular velocity about the world Y axis.
	log(".world_angular_vel.y", mWorldAngularVel[1]);
	// Record angular velocity about the world Z axis.
	log(".world_angular_vel.z", mWorldAngularVel[2]);

	// Record angular velocity about the body X axis.
	log(".angular_vel.x", mAngularVel[0]);
	// Record angular velocity about the body Y axis.
	log(".angular_vel.y", mAngularVel[1]);
	// Record angular velocity about the body Z axis.
	log(".angular_vel.z", mAngularVel[2]);

	// Record angular acceleration about the body X axis.
	log(".angular_acc.x", mAngularAcc[0]);
	// Record angular acceleration about the body Y axis.
	log(".angular_acc.y", mAngularAcc[1]);
	// Record angular acceleration about the body Z axis.
	log(".angular_acc.z", mAngularAcc[2]);

	// Record the scalar part of the attitude quaternion.
	log(".attitude_quat.w", mWorldAttitudeQuaternion[0]);
	// Record the X component of the quaternion vector part.
	log(".attitude_quat.x", mWorldAttitudeQuaternion[1]);
	// Record the Y component of the quaternion vector part.
	log(".attitude_quat.y", mWorldAttitudeQuaternion[2]);
	// Record the Z component of the quaternion vector part.
	log(".attitude_quat.z", mWorldAttitudeQuaternion[3]);
	// Queue the complete snapshot once and reuse its buffer next step.
	mLogger->submit(mSnapshot);
}

void Model::addRelativeForce(const Eigen::Vector3d &force)
{
	mTotalForce += force;
}

void Model::addRelativeTorque(const Eigen::Vector3d &torque)
{
	mTotalTorque += torque;
}

void Model::addRelativeForceAtPoint(const Eigen::Vector3d &force, const Eigen::Vector3d &point)
{
	mTotalForce += force;
	mTotalTorque += point.cross(force);
}

void Model::addWorldForce(const Eigen::Vector3d &force)
{
	mTotalForce += mRotateToBodyFrame * force;
}

void Model::addWorldForceAtPoint(const Eigen::Vector3d &force, const Eigen::Vector3d &point)
{
	mTotalForce += mRotateToBodyFrame * force;
	mTotalTorque +=
		(mRotateToBodyFrame * (point - mWorldPos)).cross(mRotateToBodyFrame * force);
}

Eigen::Vector3d Model::LinearAcc()
{
	return mAcc;
}

Eigen::Vector3d Model::AngularVel()
{
	return mAngularVel;
}

void Model::addWorldTorque(const Eigen::Vector3d &torque)
{
	mTotalTorque += mRotateToBodyFrame * torque;
}

void Model::addSensor(Sensor *sensor)
{
	if (!sensor || sensor->mModel)
		return;

	sensor->mModel = this;

	mSensors.push_back(sensor);
}

void Model::setAttitude(const Eigen::Vector4d &attitudeQuat) {}

void Model::setWorldPos(const Eigen::Vector3d &worldPos) {}

bool Model::isStatic()
{
	return mIsStatic;
}

void Model::preUpdate()
{
	/* TODO
	 *	1. Calculate forces and torques from add-ons
	 *	2. update rotation matrices
	 * */

	mWorldAttitude = worldAttitudeFromQuaternion(mWorldAttitudeQuaternion);

	double q0 = mWorldAttitudeQuaternion[0];
	double q1 = mWorldAttitudeQuaternion[1];
	double q2 = mWorldAttitudeQuaternion[2];
	double q3 = mWorldAttitudeQuaternion[3];

	mRotateToInertialFrame = Eigen::Matrix3d({
		{
			q0 * q0 + q1 * q1 - q2 * q2 - q3 * q3,
			2 * (q1 * q2 - q0 * q3),
			2 * (q1 * q3 + q0 * q2),
		},
		{
			2 * (q1 * q2 + q0 * q3),
			q2 * q2 + q0 * q0 - q1 * q1 - q3 * q3,
			2 * (q2 * q3 - q0 * q1),
		},
		{
			2 * (q1 * q3 - q0 * q2),
			2 * (q2 * q3 + q0 * q1),
			q3 * q3 + q0 * q0 - q1 * q1 - q2 * q2,
		},
	});

	mRotateToBodyFrame = mRotateToInertialFrame.inverse();

	/* log all telemetry */
	logTelemetry();
}

void Model::update()
{

	mAcc = mTotalForce / mMass - mAngularVel.cross(mVel);
	mAngularAcc =
		mInertia.inverse() * (mTotalTorque - mAngularVel.cross(mInertia * mAngularVel));
	mVel += mAcc * mTimeStep;
	mAngularVel += mAngularAcc * mTimeStep;

	mWorldLinearAcc = mRotateToInertialFrame * mAcc;
	mWorldAngularAcc = mRotateToInertialFrame * mAngularAcc;

	mWorldAttitudeQuaternion +=
		updateQuaternion(mAngularVel, mWorldAttitudeQuaternion, mTimeStep);

	mWorldLinearVel = mRotateToInertialFrame * mVel;
	mWorldAngularVel = mRotateToInertialFrame * mAngularVel;
	mWorldPos += mWorldLinearVel * mTimeStep;
}

void Model::postUpdate()
{
	for (auto sensor : mSensors)
		sensor->tick();

	/* clear forces and torques for next time step */
	mTotalForce = {0, 0, 0};
	mTotalTorque = {0, 0, 0};
}
} // namespace javelin
