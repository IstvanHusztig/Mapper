#pragma once

// The solve snapshots on disk (probe_snapshot_*; OpenSpec change per-term-probes, design D4): <prefix>solve_snapshots.bin,
// read by tools/solve_snapshot_file.py for tools/term_probes.py run. Opened on the first record and flushed after each, so
// a run that stops keeps what it had.
//
// Format 1, little endian; a string is a uint32 length and its bytes:
//   "DMSOLVE1", uint32 format, string producer ("odometry"), string run (the folder's name; a replay's: folder/settings name), string settings_hash
//   (16 hex digits, odometry_settings_hash), then records until the end of the file:
//   string stage, int32 window, string state, float64 time_s, string failure; if failure is empty:
//     uint32 T, float64 times[T], float64 along[3], uint32 n, n x (string kind, int32 node), float64 lm_factor,
//     uint8 turn_defined, uint32 sources, per source: string name, uint32 nnz, nnz x (int32 row, int32 col, float64 value)
//     for row <= col (the upper triangle), float64 gradient[n]; float64 solved[n], applied[n], damping_factor[n];
//     uint32 motions, motions x float64[n]

#include "odometry_config.h"
#include "run_reporting.h"
#include "solve_snapshot_sink.h"

#include <filesystem>
#include <fstream>
#include <string>

class FolderSolveSnapshotSink : public SolveSnapshotSink
{
public:
    // run_name: the run the file names (a replay's, as its per-term rows name it); empty: from the folder and the prefix
    FolderSolveSnapshotSink(std::filesystem::path folder, const OdometryConfig &config, std::string prefix = "", std::string run_name = "");
    void write(const WindowSolveSnapshotRecord &record) override;

    std::filesystem::path file() const { return folder_ / (prefix_ + "solve_snapshots.bin"); }
    // false when the file could not be written (the caller reports it; the run itself goes on)
    bool ok() const { return !failed_; }
    int records() const { return records_; } // records written (a failed write is not counted)

private:
    std::filesystem::path folder_;
    std::string prefix_;
    std::string run_name_;
    std::string settings_hash_;
    std::ofstream out_;
    bool failed_ = false;
    int records_ = 0;
};

// probe_snapshot_*: what was written, or, when a key is set and nothing was, why
void report_probe_snapshots(const OdometryConfig &config, const FolderSolveSnapshotSink &snapshots, Logger &logger);
