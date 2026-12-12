#pragma once

// The row form of the probes (per-term-probes, design D6): one long-format row per value, the same columns for every
// producer (the odometry's per-term table here, the Python fit and its probes on the bench), so that one reader and one
// set of queries serve all of them. A value that was not measured has no row.
//
// Columns: producer, run, settings_hash, commit, stage, level, update, window, state, iteration, t0, t1, probe, source,
// item, unknown, quantity, value, unit. The unknowns: along, side, up, roll, pitch, yaw, bias_*, offset_*, v_start_*,
// v_end_*.

#include "window_term_table.h"

#include <array>
#include <optional>
#include <string>
#include <vector>

struct ProbeRow
{
    std::string producer, run, settings_hash, commit, stage;
    std::optional<int> level, update, window;
    std::string state;
    std::optional<int> iteration;
    std::optional<double> t0, t1;
    std::string probe, source, item, unknown, quantity;
    double value = 0.0;
    std::string unit;

    bool operator==(const ProbeRow &) const = default;
};

// the column names in the file's order
const std::array<const char *, 19> &probe_row_columns();

// the unknowns of the row form, in its order
const std::array<const char *, 18> &probe_unknowns();

// what an old file did not record (the settings hash or the commit of a table written before the row form)
inline constexpr const char *kNotRecorded = "not recorded";

// the run a table's rows belong to
struct ProbeRunInfo
{
    std::string run;                          // a name for the run (the result folder's name)
    std::string settings_hash = kNotRecorded; // the odometry settings' hash
    std::string commit = kNotRecorded;        // the build's commit (the results JSON's build_info.git_commit)
};

// The odometry's per-term table names its directions along / sideways / vertical; in the row form the translation
// unknowns are along / side / up and the turn's roll / pitch / yaw (the turn about the travel, the side, the up axis).
const char *term_unknown_name(int motion, int direction);

// The rows of one window state's per-term table: per term (its in_total, cost and residuals; the total and the damping
// rows too, with in_total 0), the weight and the pull of each motion along each direction as quantities
// weight_<motion> / pull_<motion>, units 1/m2 and m (the turn 1/deg2 and deg). An empty pull (a motion the term does not
// see) and a non-finite value have no row. The same rows tools/term_probes.py makes from a window_terms.csv.
// The window's travel direction, the basis of its table (window_travel_direction): its horizontal unit vector as
// quantities along_x, along_y, and fallback 1 where the window moved less than 1 cm horizontally and took the previous
// window's direction (probe window_direction, source travel). Its rows carry the window's span: t0 = time_s, t1 = time_s +
// duration_s (t1 = t0 where the duration is not known), which --seconds turns into windows by.
std::vector<ProbeRow> window_direction_rows(const ProbeRunInfo &run, int window, double time_s, double duration_s, double along_x,
                                            double along_y, double horizontal_move_m);

std::vector<ProbeRow> window_term_table_rows(const WindowTermTable &table, const ProbeRunInfo &run, int window, const std::string &state,
                                             double time_s);
