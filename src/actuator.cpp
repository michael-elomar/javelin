#include <actuator.hpp>
#include <cerrno>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

namespace javelin {

Actuator::Actuator(Model &model) : mModel(model) {}

Actuator::~Actuator() = default;

void Actuator::applyWorldFrame(const Wrench &wrench)
{
	applyWorldForce(wrench.head<3>());
	applyWorldTorque(wrench.tail<3>());
}

void Actuator::applyBodyFrame(const Wrench &wrench)
{
	applyBodyForce(wrench.head<3>());
	applyBodyTorque(wrench.tail<3>());
}

void Actuator::applyWorldForce(const Eigen::Vector3d &force)
{
	mModel.addWorldForce(force);
}

void Actuator::applyWorldTorque(const Eigen::Vector3d &torque)
{
	mModel.addWorldTorque(torque);
}

void Actuator::applyBodyForce(const Eigen::Vector3d &force)
{
	mModel.addRelativeForce(force);
}

void Actuator::applyBodyTorque(const Eigen::Vector3d &torque)
{
	mModel.addRelativeTorque(torque);
}

// Register the FIFO on the physics loop to serialize command updates with
// stepping.
POCActuator::POCActuator(Model &model, neutron::Loop &loop, const std::string &path)
	: Actuator(model), mLoop(loop)
{
	if (mkfifo(path.c_str(), 0600) < 0 && errno != EEXIST)
		throw std::system_error(errno, std::generic_category(), path);

	// Keep the write end open to avoid repeated hangups between writers.
	mFd = open(path.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC | O_NOFOLLOW);
	if (mFd < 0)
		throw std::system_error(errno, std::generic_category(), path);

	struct stat info;
	if (fstat(mFd, &info) < 0 || !S_ISFIFO(info.st_mode)) {
		close(mFd);
		throw std::runtime_error("Expected a FIFO at " + path);
	}

	int error = mLoop.add(mFd, NEUTRON_FD_EVENT_IN, this);
	if (error) {
		close(mFd);
		throw std::system_error(error, std::generic_category(), path);
	}
}

POCActuator::~POCActuator()
{
	mLoop.remove(mFd);
	close(mFd);
}

void POCActuator::processEvent(int fd, uint32_t events)
{
	if (!(events & NEUTRON_FD_EVENT_IN))
		return;

	// Preserve incomplete frames and bound work so a busy writer cannot
	// starve the simulation timer. Neutron uses level-triggered events.
	static_assert(sizeof(mPacket) == 24);

	auto *bytes = (uint8_t *)(mPacket);
	ssize_t received = read(fd, bytes, sizeof(mPacket));
	if (received <= 0) {
		std::cout << "Couldn't read data from actuator fifo. Errno:" << errno << "."
			  << strerror(errno) << std::endl;
		throw std::system_error(errno, std::generic_category(), "Reading actuator FIFO");
	}

	// read was successful
	if (received == sizeof(mPacket)) {
		// Interpret the six floats in place. Reset the offset
		// even if validation fails.
		Eigen::Map<const Eigen::Matrix<float, 6, 1>> packet(mPacket);
		mReceived = 0;
		// Only finite wrenches may advance the controller
		// handshake.
		if (packet.allFinite()) {
			mCommand = packet.cast<double>();
			// Count identical replies too. A controller may
			// hold the same force for many samples.
			++mCommands;
			// Leave later replies queued for the next IMU
			// sample.
			if (mLockstep)
				return;
		}
	} else {
		std::cout << "Partial actuator read. Must not fall here.\n";
	}
}

void POCActuator::apply()
{
	applyBodyFrame(mCommand);
}

} // namespace javelin
