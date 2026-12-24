#pragma once

// The hashes of a recording's files (per-term-probes 11.2), computed on a thread of its own while the recording is read:
// the reading takes longer, so a run waits for nothing, and none of it reaches into the odometry with its time limit.

#include "odometry_state.h"
#include "recording_files.h"

#include <atomic>
#include <thread>
#include <vector>

class RecordingHashes
{
public:
    explicit RecordingHashes(const RecordingFiles &files);
    ~RecordingHashes(); // stops
    RecordingHashes(const RecordingHashes &) = delete;
    RecordingHashes &operator=(const RecordingHashes &) = delete;

    // waits for them; per pair the point cloud, then its IMU data; empty when a file could not be read
    std::vector<RecordedFile> wait();

private:
    std::vector<RecordedFile> files_;
    std::atomic<bool> stop_{false};
    std::thread worker_; // last: it writes the others
};
