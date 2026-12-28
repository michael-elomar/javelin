#include <javelin.hpp>
#include <sensor.hpp>
// Validate numeric arguments and report startup errors before entering the
// loop.
#include <cmath>
#include <stdexcept>
#include <iostream>

// Handle argument, FIFO and worker errors at the process boundary.
int main(int argc, char *argv[])
try {
	using namespace javelin;
	// Keep the default run unbounded and real-time. An explicit zero
	// duration
	// must remain distinguishable from an omitted duration.
	RunMode mode = RunMode::RealTime;
	double seconds = 0;
	bool bounded = false;
	// Allow test runs to choose private FIFOs while preserving controller
	// defaults.
	std::string imuPath = "/tmp/imu0";
	std::string actuatorPath = "/tmp/actuator0";
	// Parse the command line before constructing World, which opens the
	// log.
	for (int i = 1; i < argc; ++i) {
		std::string option = argv[i];
		// Help must work without creating pipes or truncating an
		// existing log.
		if (option == "--help") {
			std::cout << "javelin [--mode realtime|free|lockstep] [--duration seconds] "
				     "[--imu path] [--actuator path]\n";
			return 0;
		}
		// Every option except help consumes one following argument.
		if (++i == argc)
			throw std::invalid_argument("Missing value for " + option);
		std::string value = argv[i];
		// Require a complete, finite, nonnegative number of simulated
		// seconds.
		if (option == "--duration") {
			size_t used;
			seconds = std::stod(value, &used);
			if (used != value.size() || !std::isfinite(seconds) || seconds < 0)
				throw std::invalid_argument("Invalid duration");
			bounded = true;
		} else if (option == "--mode") {
			// Select the pacing policy without changing the model
			// or sensor rates.
			if (value == "free")
				mode = RunMode::FreeRunning;
			else if (value == "lockstep")
				mode = RunMode::Lockstep;
			else if (value == "realtime")
				mode = RunMode::RealTime;
			else
				throw std::invalid_argument("Unknown mode " + value);
		} else if (option == "--imu")
			// Keep the measurement output and command input
			// independently configurable.
			imuPath = value;
		else if (option == "--actuator")
			actuatorPath = value;
		else
			throw std::invalid_argument("Unknown option " + option);
	}

	// Declare the model first so World can detach its FIFO handler before
	// the model is destroyed, including when a run exits through an
	// exception.
	std::unique_ptr<Model> model(
		Model::create(1.0, Eigen::Matrix3d::Identity(), "body", {0, 1, 0.5}, M_PI / 6));

	// Keep the 200 Hz IMU schedule identical in every execution mode.
	model->addSensor(new ImuSensor(200, imuPath));

	World world(mode);
	world.insertModel(model.get(), actuatorPath);
	// A fresh world starts at tick zero, so duration is its absolute end
	// time.
	if (!(bounded ? world.spin(seconds) : world.spin()))
		return 1;
	// Report processing cost separately from overall simulation throughput.
	const auto &stats = world.timing();
	std::cout << "Steps " << stats.steps << ", RTF " << stats.realTimeFactor << ", max step "
		  << stats.maxStepUs << " us";
	// Only real-time runs have wall-clock deadlines to compare against.
	if (mode == RunMode::RealTime)
		std::cout << ", max lateness " << stats.maxLatenessUs << " us, missed deadlines "
			  << stats.missedDeadlines;
	std::cout << '\n';
	return 0;
} catch (const std::exception &error) {
	// Give the shell a failure status and keep diagnostics separate from
	// metrics.
	std::cerr << "Javelin: " << error.what() << '\n';
	return 1;
}
