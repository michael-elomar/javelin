#include "javelin.hpp"
// Standalone logging still uses wall time. The writer also needs a batch
// timeout.
#include <logger.hpp>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <stdexcept>

namespace javelin {

// Only standalone calls use epoch time. Model snapshots supply simulation time.
static uint64_t wallTimeUs()
{
	using namespace std::chrono;
	return duration_cast<microseconds>(system_clock::now().time_since_epoch()).count();
}

// Share file setup with the path constructor and fall back to the working
// directory when HOME is absent.
TelemetryLogger::TelemetryLogger()
	: TelemetryLogger(std::string(std::getenv("HOME") ? std::getenv("HOME") : ".") + "/log.bin")
{
}

// Open and validate the destination before a worker can observe it.
TelemetryLogger::TelemetryLogger(const std::string &filename)
	: mLogFile(filename, std::ios::binary | std::ios::trunc)
{
	if (!mLogFile)
		throw std::runtime_error("Failed to open binary log file: " + filename);
	// Start one writer per stream so disk access stays off the physics
	// thread.
	mWriter = std::thread(&TelemetryLogger::writeLoop, this);
}

TelemetryLogger::~TelemetryLogger()
{
	// Publish the stop request under the same mutex used by the writer.
	{
		std::lock_guard<std::mutex> lock(mLogMutex);
		mStopping = true;
	}
	// Release the mutex before joining so the writer can drain the last
	// batch.
	mReady.notify_all();
	mWriter.join();
}

// Preserve the reader's binary layout by appending each scalar separately.
// Writing a C++ struct here could introduce padding between the fields.
void TelemetryLogger::append(std::string &buffer,
			     uint64_t timestamp,
			     const std::string &field,
			     double value)
{
	// A truncated one-byte length would misalign all subsequent records.
	if (field.size() > UINT8_MAX)
		throw std::length_error("Telemetry field exceeds 255 bytes");
	// Store the timestamp, byte-counted name and value in native byte
	// order.
	buffer.append(reinterpret_cast<const char *>(&timestamp), sizeof(timestamp));
	buffer.push_back(static_cast<char>(field.size()));
	buffer.append(field);
	buffer.append(reinterpret_cast<const char *>(&value), sizeof(value));
}

// Submit a complete snapshot under one lock so its fields stay together.
void TelemetryLogger::submit(std::string &snapshot)
{
	// Bound memory even in free-running mode. Backpressure preserves data.
	constexpr size_t limit = 1024 * 1024;
	// Release the mutex while waiting for capacity. A failed worker cannot
	// make room, so wake blocked producers on errors as well.
	std::unique_lock<std::mutex> lock(mLogMutex);
	mReady.wait(lock, [&] { return mBuffer.size() < limit || mFailed; });
	if (mFailed)
		throw std::runtime_error("Telemetry write failed");
	// Copy the bytes before clearing the model's reusable storage.
	mBuffer.append(snapshot);
	snapshot.clear();
	// Wake the writer at 64 KiB to amortize stream calls across many ticks.
	if (mBuffer.size() >= 65536)
		mReady.notify_all();
}

// Request an immediate drain even when the last batch is below the threshold.
void TelemetryLogger::flush()
{
	std::unique_lock<std::mutex> lock(mLogMutex);
	mFlushPending = true;
	mReady.notify_all();
	// The writer may already have swapped the queue into its private
	// buffer.
	// Wait for that write too, or report its failure to the caller.
	mReady.wait(lock, [&] { return (mBuffer.empty() && !mWriting) || mFailed; });
	if (mFailed)
		throw std::runtime_error("Telemetry write failed");
}

// Only this worker writes to the stream after construction.
void TelemetryLogger::writeLoop()
{
	std::string batch;
	std::unique_lock<std::mutex> lock(mLogMutex);
	// On shutdown, continue until all queued snapshots have been consumed.
	while (!mStopping || !mBuffer.empty()) {
		// Give small batches up to 50 ms to grow unless a caller needs
		// the data now.
		if (!mStopping && !mFlushPending && mBuffer.size() < 65536)
			mReady.wait_for(lock, std::chrono::milliseconds(50));
		mFlushPending = false;
		// A timeout or unrelated notification may leave the queue
		// empty.
		if (mBuffer.empty())
			continue;

		// Swap allocations under the lock so producers can reuse the
		// empty buffer.
		batch.swap(mBuffer);
		mWriting = true;
		// Allow the next batch to accumulate while the current one goes
		// to disk.
		lock.unlock();
		mReady.notify_all();
		// Flush once per batch so readers see progress without a flush
		// per field.
		mLogFile.write(batch.data(), batch.size());
		mLogFile.flush();
		batch.clear();
		// Publish completion and stream status together before waking
		// waiters.
		lock.lock();
		mWriting = false;
		mFailed = !mLogFile;
		mReady.notify_all();
		// Report failures here too, since shutdown may have no producer
		// left to notify.
		if (mFailed) {
			std::cerr << "Telemetry write failed\n";
			return;
		}
	}
}

// Standalone calls retain the original wall-clock timestamps.
void TelemetryLogger::log(const std::string &field, double value)
{
	// Build the record locally so encoding does not hold the shared queue
	// lock.
	std::string data;
	append(data, wallTimeUs(), field, value);
	submit(data);
}

// Give a standalone group one wall-clock timestamp and one queue submission.
void TelemetryLogger::log(const std::map<std::string, double> &fields)
{
	std::string data;
	const auto timestamp = wallTimeUs();
	for (const auto &[field, value] : fields)
		append(data, timestamp, field, value);
	submit(data);
}

TelemetryReader::TelemetryReader(const std::string &filename) : filename(filename)
{
	logFile.open(filename, std::ios::binary | std::ios::in);
	if (!logFile.is_open()) {
		throw std::runtime_error("Failed to open binary log file: " + filename);
	}
}

TelemetryReader::~TelemetryReader()
{
	if (logFile.is_open()) {
		logFile.close();
	}
}

std::vector<TelemetryEntry> TelemetryReader::readAll()
{
	std::vector<TelemetryEntry> entries;
	TelemetryEntry entry;

	while (readNext(entry)) {
		entries.push_back(entry);
	}

	return entries;
}

bool TelemetryReader::readNext(TelemetryEntry &entry)
{
	return readEntry(entry);
}

void TelemetryReader::reset()
{
	logFile.clear();                 // Clear any error flags
	logFile.seekg(0, std::ios::beg); // Seek to the beginning
}

bool TelemetryReader::readEntry(TelemetryEntry &entry)
{
	// Read timestamp (8B)
	if (!logFile.read(reinterpret_cast<char *>(&entry.timestamp), sizeof(entry.timestamp))) {
		return false; // End of file or error
	}

	// Read field name length (1B)
	uint8_t fieldLength;
	if (!logFile.read(reinterpret_cast<char *>(&fieldLength), sizeof(fieldLength))) {
		return false;
	}

	// Read field name (N B)
	entry.field.resize(fieldLength);
	if (!logFile.read(&entry.field[0], fieldLength)) {
		return false;
	}

	// Read value (8B)
	if (!logFile.read(reinterpret_cast<char *>(&entry.value), sizeof(entry.value))) {
		return false;
	}

	return true;
}

} // namespace javelin
