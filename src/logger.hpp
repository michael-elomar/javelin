#pragma once

#include <Eigen/Eigen>
#include <vector>
#include <fstream>
#include <map>
#include <mutex>
// The writer sleeps between batches while the main loop handles stop signals.
#include <condition_variable>
#include <thread>
#include <string>
#include <neutron.hpp>
#include <javelin-cc/imu.pb.h>

namespace javelin {

class TelemetryLogger {
private:
	std::ofstream mLogFile;
	std::mutex mLogMutex;
	// Producers fill one shared buffer. The writer swaps it out
	// under the mutex and releases the lock before touching the
	// file.
	std::condition_variable mReady;
	std::thread mWriter;
	std::string mBuffer;
	// Keep shutdown, stream failure and explicit flush requests
	// separate. An empty queue can still have a write in progress.
	bool mStopping{false};
	bool mFailed{false};
	bool mWriting{false};
	bool mFlushPending{false};
	void writeLoop();

public:
	TelemetryLogger();
	// Opening a filename starts a writer and truncates the file, so
	// require explicit construction.
	explicit TelemetryLogger(const std::string &filename);
	~TelemetryLogger();

	// Submit one complete model snapshot to the background writer.
	void submit(std::string &snapshot);
	// Wait for queued and in-flight batches before reading the
	// completed log.
	void flush();
	// Standalone callers can still log individual fields or a map
	// using wall time.
	void log(const std::string &field, double value);
	void log(const std::map<std::string, double> &fields);
	// Encode into caller-owned storage so a model can submit all
	// its fields together.
	static void append(std::string &buffer,
			   uint64_t timestamp,
			   const std::string &field,
			   double value);
};

struct TelemetryEntry {
	// Model records use the simulated tick origin. Standalone
	// records retain epoch time.
	uint64_t timestamp; // Simulation microseconds for world
			    // snapshots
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
} // namespace javelin
