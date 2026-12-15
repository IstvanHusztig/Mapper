#pragma once

// A saved result as the result view shows it (per-term-probes 10.2, design D28): the final trajectory, the windows of
// its record with their verdicts and readings, the run's settings, and the final cloud thinned to the overview's grid,
// with what the saved clouds do not cover named. Read from the result's folder alone (saved_result_folder.h), without
// the recording or its cache; the logic here has no file.

#include "odometry_config.h"
#include "run_result.h"
#include "window.h"
#include "window_verdict.h"

#include <Eigen/Core>

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <unordered_set>
#include <vector>

// one point of the final cloud, in the world
struct SavedPoint
{
    Eigen::Vector3f position;
    float reflectivity = 0.0f; // the saved intensity
    double time_s = 0.0;       // on the recording's clock, as the trajectory's nodes
};

// one window of the record
struct SavedWindow
{
    int window = 0;                       // 1-based
    double first_time_s = 0.0;            // its first and last node, on the recording's clock
    double last_time_s = 0.0;
    std::optional<WindowVerdict> verdict; // empty: not judged (a record of schema 2, or a window the run did not judge)
    std::optional<WindowReadings> readings;
};

struct SavedResult
{
    std::string name;                    // the result folder's name
    std::vector<ResultNode> trajectory;  // the final trajectory, in time order
    std::vector<SavedWindow> windows;    // from the record; empty without one
    std::string record_note;             // why there are no windows (no record, or why it was refused); empty when read
    bool settings_read = false;          // the result's dMapper_params_*.toml
    OdometryConfig settings;
    std::vector<SavedPoint> cloud;       // thinned to cloud_voxel_m, at most the cap
    std::size_t points_read = 0;         // in the saved clouds
    double cloud_voxel_m = 0.0;          // the grid used: the asked one, or coarser where the cap needed it
    bool cloud_capped = false;           // the asked grid gave more than the cap: the whole cloud on a coarser grid
    std::vector<std::string> coverage;   // what the saved clouds do not cover, one line each; empty: all of it
};

// One point per voxel of the grid, the first that comes, up to a number of points.
class VoxelThinning
{
public:
    VoxelThinning(double voxel_m, std::size_t max_points) : voxel_m_(voxel_m), max_points_(max_points) {}
    // true if the point was kept (added to `out`)
    bool add(const SavedPoint &point, std::vector<SavedPoint> &out);
    bool capped() const { return capped_; }

private:
    double voxel_m_;
    std::size_t max_points_;
    std::unordered_set<std::uint64_t> voxels_;
    bool capped_ = false;
};

// The points, already one per voxel of `voxel_m`, thinned again over the whole walk on a grid 1.25 times coarser at a
// time until at most `max_points` are left: the cap thins evenly, it never drops the end of the walk (master review,
// 2026-12-15). Returns the grid used (`voxel_m` when they already fit); keeps the first point of each voxel, in order.
// A cancel throws, as reading does.
double thin_to_cap(std::vector<SavedPoint> &points, double voxel_m, std::size_t max_points,
                   const std::atomic<bool> *cancel = nullptr);

// For each node, the window (0-based index into `windows`) it belongs to: the first window whose last node is not
// before it; windows.size() for a node after the last window, or when there are no windows. Both in time order.
std::vector<std::size_t> windows_of_nodes(const std::vector<ResultNode> &trajectory, const std::vector<SavedWindow> &windows);

// The time range a chunk's saved points must lie in: its nodes' range, widened by `margin_s`. A chunk whose points
// fall outside it was saved with other time units or belongs to another trajectory.
bool cloud_times_fit(double cloud_first_s, double cloud_last_s, double nodes_first_s, double nodes_last_s, double margin_s = 1.0);
