#include "javelin.hpp"
#include <cerrno>
#include <fcntl.h>
#include <system_error>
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

FifoActuator::FifoActuator(Model &model, neutron::Loop &loop,
			   const std::string &path)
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

FifoActuator::~FifoActuator()
{
	mLoop.remove(mFd);
	close(mFd);
}

void FifoActuator::processEvent(int fd, uint32_t events)
{
	if (!(events & NEUTRON_FD_EVENT_IN))
		return;

	// Preserve incomplete frames and bound work so a busy writer cannot
	// starve the simulation timer. Neutron uses level-triggered events.
	static_assert(sizeof(mPacket) == 24);
	auto *bytes = reinterpret_cast<unsigned char *>(mPacket);
	for (int i = 0; i < 256; ++i) {
		ssize_t n = read(fd, bytes + mReceived, sizeof(mPacket) - mReceived);
		if (n < 0 && errno == EINTR)
			continue;
		if (n == 0 || (n < 0 && errno == EAGAIN))
			return;
		if (n < 0)
			throw std::system_error(errno, std::generic_category(),
						"Reading actuator FIFO");

		mReceived += n;
		if (mReceived == sizeof(mPacket)) {
			Eigen::Map<const Eigen::Matrix<float, 6, 1>> packet(mPacket);
			if (packet.allFinite())
				mCommand = packet.cast<double>();
			mReceived = 0;
		}
	}
}

void FifoActuator::apply()
{
	applyBodyFrame(mCommand);
}

} // namespace javelin
