#pragma once

// One saved result, as the report of one run reads it (per-term-probes, design D26): the feature table's readings per
// window, the per-term rows where they were recorded, the settings the run used, the final trajectory in recorder
// time and, where one is named, the log. Read by an adapter (run_result_folder.h); the matching of windows to nodes and
// the placing of the chunks are here, apart from any file.

#include "probe_rows.h"

#include <Eigen/Geometry>

#include <map>
#include <optional>
#include <string>
#include <vector>

#include "odometry_config.h"
#include "odometry_state.h"
#include "window.h"

// One window's line of the feature table: its number, time and duration, and every column by name as written.
struct ResultWindow
{
    int window = 0;
    double time_s = 0.0, duration_s = 0.0;
    std::map<std::string, std::string> columns;
    // the column's value; nullopt where it is empty, NOT MEASURED, not a number or not in the table
    std::optional<double> value(const std::string &column) const;
    // the column's text; empty where it is not in the table
    std::string text(const std::string &column) const;
};

// One node of the final trajectory: recorder time [s] and the world pose (chunk pose times the pose in the chunk).
struct ResultNode
{
    double time_s = 0.0;
    Eigen::Affine3d pose = Eigen::Affine3d::Identity();
    int chunk = 0;
};

// One chunk as saved: its world pose (session_poses.mrp) and its nodes relative to the chunk's first node.
struct ResultChunk
{
    Eigen::Affine3d pose = Eigen::Affine3d::Identity();
    std::vector<ResultNode> nodes; // pose relative to the chunk
};

struct RunResult
{
    std::string run;                     // the result folder's name
    std::vector<ResultWindow> windows;   // in window order
    std::string windows_from;            // what they were read from, by name
    std::vector<RecordedFile> recording; // the files the run read, by their content; empty where its record does not say
    bool terms_recorded = false;         // the result's own window_terms.csv was there
    std::vector<ProbeRow> term_rows;     // its rows (with the windows' travel directions)
    bool settings_read = false;
    OdometryConfig settings;             // the run's parameters file, or the one named on the command line
    std::string settings_version;        // its [version_info], as written
    std::vector<ResultNode> trajectory;  // the final trajectory, in time order
    // the solver's own readings per window (window number - 1), where the result holds them (its window record or
    // odometry_snapshot.bin)
    std::optional<std::vector<std::optional<WindowReadings>>> solver_readings;
    std::optional<LoopClosureSummary> loop_closure; // from its results file; empty where that has no such block
    bool log_given = false;
    std::vector<std::string> log_lines;  // the run's own log, or the one named on the command line
    std::vector<std::string> not_recorded; // what the report cannot read from this result, by name
};

// The chunks placed into the world: node pose = chunk pose * pose in the chunk; in time order.
std::vector<ResultNode> place_chunks(const std::vector<ResultChunk> &chunks);

// Half a unit in the last significant digit of a value written with that many significant digits (the feature table
// writes 9, dropping trailing zeros, so "1" stands for 1.00000000): 0.5 * 10^(floor(log10 |v|) - digits + 1); 0 for 0.
double printed_half_step(double value, int significant_digits = 9);

// The nodes of one window: its first node (time_s after the first window's first node) and its last (time_s +
// duration_s), each the one node within the precision the times were printed with (9 significant digits).
struct WindowNodes
{
    int window = 0;
    size_t first = 0, last = 0; // indices into the trajectory
};

// Every window matched to its nodes. The first window's first node is the trajectory's first node (time_s 0). Throws
// std::runtime_error naming the window when no node or more than one node lies within the printed precision.
std::vector<WindowNodes> match_windows_to_nodes(const std::vector<ResultWindow> &windows, const std::vector<ResultNode> &trajectory);
