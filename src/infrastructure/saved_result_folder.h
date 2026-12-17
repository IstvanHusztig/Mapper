#pragma once

// The adapter that reads a saved result for the result view (per-term-probes 10.2; saved_result.h): the final
// trajectory (each chunk's trajectory_lio_<n>.csv placed by session_poses.mrp), the window record of the result
// (find_window_record), the run's dMapper_params_*.toml, and each chunk's scan_lio_<n>.laz placed by its pose and
// read at the overview's finest grid and thinned by shape (overview_thinning.h). Only the overview is written, into
// the result's `overview` folder (overview_file.h); no file of the result changes.

#include "full_density.h"
#include "run_reporting.h"
#include "saved_result.h"

#include <atomic>
#include <cstddef>
#include <filesystem>
#include <vector>
#include <Eigen/Geometry>
#include <functional>

struct SavedResultOptions
{
    // the overview's grids (design D28; provisional until the user's look, 2026-12-15); equal: a uniform grid
    double finest_m = 0.025;
    double coarsest_m = 0.10;
    // points kept at most; above, coarser grids over the whole walk. 0: from this machine's free memory
    // (overview_points_for_memory in memory_budget.h; the user, 2026-12-17: no fixed limit)
    std::size_t max_points = 0;
    // the overview saved in the result (overview/overview.bin): read when it was built with these values from these
    // chunk clouds, otherwise built and saved; false: built and not saved
    bool keep_overview = true;
};

// How far an opening has come, for the window to show (the user, 2026-12-15: a large result opened for minutes without
// a sign that it was working). Written by the reading thread, read by the window's; `changed` (if set) is called from
// the reading threads after each change.
struct SavedResultProgress
{
    enum Step : int
    {
        Trajectory,    // the trajectory, the record and the settings
        SavedOverview, // the overview saved with the result
        ChunkClouds,   // the chunks' clouds, chunks_done of chunks
        Shape,         // the overview thinned by shape
        Saving,        // the overview saved for the next opening
        Levels,        // the overview's coarser levels, for a section loaded beside it
        Done
    };
    std::atomic<int> step{Trajectory};
    std::atomic<std::size_t> chunks_done{0};
    std::atomic<std::size_t> chunks{0};
    std::function<void()> changed;

    void set(Step s)
    {
        step = s;
        if (changed)
            changed();
    }
};
// the step in words ("reading the chunk clouds")
const char *progress_step_words(int step);

// Throws std::runtime_error naming the file and what is wrong when there is no trajectory, a chunk's points are not on
// its trajectory's clock (time units), or `cancel` was set (the message says so). A result without a record, without
// its settings file or with chunk clouds missing is read, and says what it lacks (record_note, settings_read, coverage).
SavedResult read_saved_result(const std::filesystem::path &folder, const SavedResultOptions &options, const std::atomic<bool> *cancel,
                              Logger &logger, SavedResultProgress *progress = nullptr);

// A result's chunk clouds at full density, one chunk at a time (the result view's detail, per-term-probes 10.2b): each
// chunk's scan_lio_<n>.laz placed by its pose, every point in the file's order. Reads nothing but the trajectory's
// files when made (throws as read_saved_result without them); changes no file.
class FullDensityReader
{
public:
    explicit FullDensityReader(const std::filesystem::path &folder);
    std::size_t chunks() const { return poses_.size(); }
    // each chunk's first and last node, on the recording's clock
    const std::vector<ChunkTimes> &times() const { return times_; }
    // empty when its file is missing; throws std::runtime_error for a damaged file or when `cancel` was set
    std::vector<SavedPoint> read(std::size_t chunk, const std::atomic<bool> *cancel) const;

private:
    std::filesystem::path folder_;
    std::vector<Eigen::Affine3d, Eigen::aligned_allocator<Eigen::Affine3d>> poses_;
    std::vector<ChunkTimes> times_;
};
