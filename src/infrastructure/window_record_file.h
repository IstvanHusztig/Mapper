#pragma once

// The record of a run on disk (per-term-probes D14, D32; task 19.1). A folder record_<invocation id> in the output folder,
// reserved before the run's work starts (two runs into one folder get two), holding:
//   window_record.csv        one row per window: the solve (iterations, stop reason, steps), the hand-off, the map
//                            rebuild, the window as the loop left it (gyro bias, velocities, readings) and the carry
//                            handed on; doubles in their shortest form that reads back exactly, a value a window does
//                            not have empty (never 0)
//   window_record_nodes.bin  every node's final pose, binary (format 2: the text file with both poses was 99 % of the
//                            record, 25 % of a short result): the word DMWRNODE, the schema (uint32), the number of
//                            windows (uint64), then per window its number from 1 (uint32), its node count (uint32) and
//                            per node twelve doubles (x, y, z, the rotation row by row), in the machine's byte order.
//                            A window's motion-model poses are not kept: its own solve and tail re-propagation read
//                            them and nothing after it; a rebuilt window has them equal to its poses, as the end of
//                            the odometry sets them
//   run_manifest.json        written last: schema, dMapper version and commit, odometry settings hash, the run's window
//                            count, the rows' first and last window and count, how the odometry ended, and the recording's
//                            files by their content (role, name, bytes, sha256; none in a record from before 2026-12-24)
// A folder without a manifest is a partial record; the reader refuses it, and a manifest whose count, windows or order
// does not match the rows.

#include "odometry_config.h"
#include "window_record.h"

#include <cstdint>
#include <filesystem>
#include <string>

// 2 (2026-12-14): the node file binary with the final pose only; a record of schema 1 is refused (made again by a run)
// 3 (2026-12-14): each window's verdict (flags and the readings they were judged from); a record of schema 2 still
// reads, its windows without a verdict
// 4 (2026-12-20): whether the pattern measured the window (pattern_measured); older records read as not measured
// 5 (2026-12-22): whether the path was moved there (place_found_again); older records read as not moved
constexpr int kWindowRecordSchemaVersion = 5;
constexpr int kWindowRecordOldestSchema = 2; // the oldest schema this build reads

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
