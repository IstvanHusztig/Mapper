#pragma once

// A saved result as the result view shows it (per-term-probes 10.2, design D28): the final trajectory, the windows of
// its record with their verdicts and readings, the run's settings, and the final cloud thinned to the overview's grid,
// with what the saved clouds do not cover named. Read from the result's folder alone (saved_result_folder.h), without
// the recording or its cache; the logic here has no file.

#include "odometry_config.h"
#include "place_notes.h"
#include "run_result.h"
#include "window.h"
#include "window_verdict.h"

#include <Eigen/Core>

#include <array>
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
    std::uint16_t reflectivity = 0; // as recorded
    std::uint16_t normalized = 0;   // the saved intensity: normalized for the angle of incidence (reflectivity-normalization);
                                    // equal to reflectivity where the run saved it as recorded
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
    std::optional<Eigen::Vector3d> last_position; // its last node as the odometry left it, before the later stages;
                                                  // before the odometry's own move too where readings->place_found_again
};

struct WindowRecord; // window_record.h
// a record's windows
std::vector<SavedWindow> saved_windows_of(const WindowRecord &record);

struct SavedResult
{
    std::string name;                    // the result folder's name
    std::vector<ResultNode> trajectory;  // the final trajectory, in time order
    std::vector<SavedWindow> windows;    // from the record; empty without one
    std::string record_note;             // why there are no windows (no record, or why it was refused); empty when read
    bool settings_read = false;          // the result's dMapper_params_*.toml
    OdometryConfig settings;
    std::vector<SavedPoint> cloud;       // the overview, thinned by shape (overview_thinning.h), at most the cap
    std::vector<std::uint8_t> cloud_levels; // per cloud point: on how many coarser grids it is kept (coarser_levels)
    double cloud_finest_m = 0.0;         // the grid those levels start from
    bool normalized_reflectivity = false; // the run normalized it: the points' two values differ
    std::size_t points_read = 0;         // in the saved clouds
    // by the kind of cell, flat inside a surface, rough, detail (CellKind): the grid each was thinned on (the asked
    // ones, or coarser where the cap needed it), its cells and the points kept
    std::array<double, 3> cloud_grids_m{};
    std::array<std::size_t, 3> cells_by_kind{};
    std::array<std::size_t, 3> points_by_kind{};
    std::string overview_shape;          // describe_overview: why cells are not flat, the thickness quantiles
    bool cloud_capped = false;           // the asked grids gave more than the cap: coarser grids, over the whole walk
    std::vector<std::string> coverage;   // what the saved clouds do not cover, one line each; empty: all of it
    bool overview_reused = false;        // read from the overview saved in the result: no point of its clouds read
    std::string overview_note;           // why it was built, and whether it was saved; empty when reused
    // the places to check as the user left them (places_to_check.json, per-term-probes 10.3b); empty: none saved, the
    // found places are the list
    std::optional<PlaceNotes> place_notes;
    std::string place_notes_note; // why a saved list was not used; empty otherwise
    std::int64_t place_notes_stamp = 0; // the list file's fingerprint when it was read (write_place_notes); 0: none
};

// What the cloud stage of the loader gives, saved in the result's `overview` folder and read by its later openings
// (per-term-probes 10.2b): the overview and what was said about it
struct SavedOverview
{
    std::vector<SavedPoint> cloud;
    std::size_t points_read = 0;
    std::size_t fine_points = 0; // on the finest grid
    std::array<double, 3> grids_m{};
    std::array<std::size_t, 3> cells{};
    std::array<std::size_t, 3> kept{};
    bool capped = false;
    std::string shape;                 // describe_overview
    std::vector<std::string> coverage; // the cloud stage's lines (missing chunk files, the cap)
};

// What an overview was built from: another value builds it again
struct OverviewSource
{
    std::string file;              // a chunk cloud's name
    std::int64_t bytes = -1;       // -1: missing
    std::int64_t modified = 0;     // its last write time, in the file system's ticks
    bool operator==(const OverviewSource &) const = default;
};

struct OverviewKey
{
    int rule_version = 0;               // overview_rule_version
    double finest_m = 0.0, coarsest_m = 0.0;
    std::uint64_t max_points = 0;
    std::vector<double> rule;           // the shape rule's constants, in a fixed order
    std::vector<OverviewSource> sources;
    bool operator==(const OverviewKey &) const = default;
};

// Whether a saved overview serves the one asked (master review of 12e81a05: the cap follows the free memory, which
// moves): every value but the cap equal; it holds no more points than the cap asked; and one that was cut at its cap
// was cut at a cap at least as high (the raised grids stop at the same step), while one never cut serves any cap that
// holds it.
bool overview_serves(const OverviewKey &saved, std::size_t saved_points, bool saved_capped, const OverviewKey &asked);

// The voxel of a position on a grid, on one lattice from the map's origin: 21 bits a coordinate (+-1048576 voxels,
// +-26 km at 0.025 m) around it.
std::uint64_t voxel_key(const Eigen::Vector3f &p, double grid_m);
// the same from a voxel's integer coordinates
std::uint64_t voxel_key(std::int64_t x, std::int64_t y, std::int64_t z);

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


// For each node, the window (0-based index into `windows`) it belongs to: the first window whose last node is not
// before it; windows.size() for a node after the last window, or when there are no windows. Both in time order.
std::vector<std::size_t> windows_of_nodes(const std::vector<ResultNode> &trajectory, const std::vector<SavedWindow> &windows);

// The time range a chunk's saved points must lie in: its nodes' range, widened by `margin_s`. A chunk whose points
// fall outside it was saved with other time units or belongs to another trajectory.
bool cloud_times_fit(double cloud_first_s, double cloud_last_s, double nodes_first_s, double nodes_last_s, double margin_s = 1.0);
