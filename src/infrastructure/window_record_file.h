#pragma once

// The record of a run on disk (per-term-probes D14, D32; task 19.1). A folder record_<invocation id> in the output folder,
// reserved before the run's work starts (two runs into one folder get two), holding:
//   window_record.csv        one row per window: the solve (iterations, stop reason, steps), the hand-off, the map
//                            rebuild, the window as the loop left it (gyro bias, velocities, readings) and the carry
//                            handed on; doubles in their shortest form that reads back exactly, a value a window does
//                            not have empty (never 0)
//   window_record_nodes.csv  one row per node: the final pose and the motion-model pose (x, y, z, rotation row by row)
//   run_manifest.json        written last: schema, dMapper version and commit, odometry settings hash, the run's window
//                            count, the rows' first and last window and count, and how the odometry ended
// A folder without a manifest is a partial record; the reader refuses it, and a manifest whose count, windows or order
// does not match the rows.

#include "odometry_config.h"
#include "window_record.h"

#include <cstdint>
#include <filesystem>
#include <string>

constexpr int kWindowRecordSchemaVersion = 1;

// writes the record into `folder` (created if missing); false with `why` if a file can't be written
bool write_window_record(const std::filesystem::path &folder, const WindowRecord &record, const OdometryConfig &config, std::string &why);

struct WindowRecordManifest
{
    int schema_version = 0;
    std::string dmapper_version;
    std::string commit;
    std::string settings_hash; // hex, as the probe rows carry it
    std::string stage;         // "odometry"
};

// false with `why` for a missing manifest (a partial record), a file that can't be read, a value that is not a number
// where one must be, rows that do not match the manifest, or a window doubled, missing or out of order
bool read_window_record(const std::filesystem::path &folder, WindowRecord &record, WindowRecordManifest &manifest, std::string &why);

// the record folder of a result: `path` itself when it holds a run_manifest.json, else its one record_* subfolder; false
// with `why` (naming them) when there is none or more than one
bool find_window_record(const std::filesystem::path &path, std::filesystem::path &folder, std::string &why);

// a new folder record_<date-time>[_n] in `output`, created now (reserved before the work starts)
std::filesystem::path reserve_record_folder(const std::filesystem::path &output);

class FolderWindowRecordSink : public WindowRecordSink
{
public:
    // nothing is created until reserve() or write()
    FolderWindowRecordSink(std::filesystem::path output, const OdometryConfig &config) : output_(std::move(output)), config_(config) {}
    // reserves the folder now (a run calls it before its work starts); without it write() reserves one
    void reserve();
    bool write(const WindowRecord &record, std::string &why) override;
    const std::filesystem::path &folder() const { return folder_; }

private:
    std::filesystem::path output_;
    const OdometryConfig &config_;
    std::filesystem::path folder_;
};
