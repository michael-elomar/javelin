#pragma once

#include <Eigen/Eigen>
#include <string>
#include <neutron.hpp>
#include <javelin-cc/imu.pb.h>
#include <javelin.hpp>

namespace javelin {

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

class POCActuator final : public Actuator, private neutron::Loop::Handler {
public:
	// Share the world's event loop so commands are applied between physics
	// steps.
	POCActuator(Model &model, neutron::Loop &loop, const std::string &path);
	~POCActuator() override;
	POCActuator(const POCActuator &) = delete;
	POCActuator &operator=(const POCActuator &) = delete;

	void apply();

private:
	// World counts accepted commands to distinguish a complete response
	// from a partial read or an unrelated event on the same loop.
	friend class World;
	uint64_t mCommands{0};
	bool mLockstep{false};
	void processEvent(int fd, uint32_t events) override;

	neutron::Loop &mLoop;
	int mFd;

	Wrench mCommand{Wrench::Zero()};
	float mPacket[6];
	size_t mReceived{0};
};

} // namespace javelin
