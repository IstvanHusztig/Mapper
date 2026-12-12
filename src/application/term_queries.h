#pragma once

// The per-term tool's questions on the row form (per-term-probes, design D13, D17, D30): who held and who pushed a window,
// where sources fought, where one source dominated. One implementation, used by `dMapper --probe`, the report of a run and
// the result view.
//
// A moment is one place a solve can be read: for the odometry's per-term table a window, its state (guess or result), a
// motion and a direction; for the fit's share rows a solve, a stretch and an unknown. Each source of the moment has
//   - its contribution: what it adds to the step all sources want together (table: w p / sum(w), so that the
//     contributions add up to the net; fit: its share of the applied move, a mean per node), in m or deg;
//   - its stiffness share: w / sum(w), how much of the restraint along the motion is its (table only; the fit's share
//     rows have none).
// "What held" is answered by stiffness, "what pushed" by contribution: a restraint without a pull has a contribution of
// zero and can still hold most of the window (D17). Only the sources in the solve's total count; the table's own total,
// damping and information rows do not.

#include "probe_rows.h"

#include <optional>
#include <string>
#include <vector>

struct SourceReading
{
    std::string source;
    double contribution = 0.0;          // m or deg
    std::optional<double> stiffness;    // share of sum(w), 0..1; none for the fit's share rows
    std::optional<double> weight, pull; // the table's own values; no pull: a motion the source does not see
};

struct TermMoment
{
    std::string producer, run, solve; // solve: a label ("odometry w489 guess", "revisit L2 u3")
    std::optional<int> window;
    std::string state;
    double t0 = 0.0, t1 = 0.0;
    std::string motion; // shift, stretch, curve, turn (table); "share" for the fit
    std::string unknown;
    std::string unit;   // m or deg
    double nodes = 1.0; // the nodes the fit's stretch holds (its shares are means per node); 1 for a table window
    std::vector<SourceReading> sources; // in the order of the rows
    double net = 0.0;                   // the sum of the contributions
    std::optional<double> table_net;    // the table's own total pull, where it has one (equal to net within rounding)
    std::optional<std::pair<double, double>> direction; // the window's horizontal travel direction (table only), where recorded
    bool direction_fallback = false;                    // the window moved less than 1 cm and took the previous direction
};

// the smallest contribution a fight counts with: 1 mm for a move, 0.01 deg for a turn (design D8)
double term_unit_floor(const std::string &unit);

// What a query reads: the windows (none: every window), the state, motion and unknown (empty: every one).
struct TermFilter
{
    std::optional<std::pair<int, int>> windows;
    std::optional<std::pair<double, double>> seconds; // for the fit's rows, which have no windows
    std::string state, motion, unknown, producer;
};

// The moments of the rows: from the odometry's per-term table rows (probe window_terms) and from the fit's share rows
// (probe share, means per node). Rows of other probes are not read.
std::vector<TermMoment> term_moments(const std::vector<ProbeRow> &rows, const TermFilter &filter);

enum class TermQuantity
{
    Stiffness,
    Contribution
};

// who: per (run, state, motion, unknown) over the selected moments, each source's stiffness share (pooled: the sum of its
// weights over the sum of all weights) and its contribution: per solve the mean per node over the solve's stretches (a
// table window is one node), summed over the solves (as the Python who of the fit's rows did), the net, the source's part of the net, and
// its role: "pushes" (its contribution has the net's sign and is above the floor), "against" (the opposite sign, above the
// floor), "holds" (no push either way, but at least a tenth of the stiffness). Sorted by the quantity asked for.
struct WhoLine
{
    std::string producer, run, state, motion, unknown, unit, source;
    int moments = 0;
    std::optional<double> stiffness;
    double contribution = 0.0;
    double net = 0.0;
    std::string role;
};
std::vector<WhoLine> term_who(const std::vector<TermMoment> &moments, TermQuantity by);

// fights: per moment, the largest positive and the largest negative contribution, the net and
// fight = min(|pos|, |neg|) / max(|net|, floor); only where both are beyond the floor. Largest fight first.
struct FightLine
{
    const TermMoment *moment = nullptr;
    std::string pushes, holds;
    double push = 0.0, hold = 0.0, fight = 0.0;
};
std::vector<FightLine> term_fights(const std::vector<TermMoment> &moments);

// dominates: the moments where `source` is the largest by the quantity and its part (its stiffness share, or its
// |contribution| over the sum of all |contributions|) is at least `least`.
struct DominatesLine
{
    const TermMoment *moment = nullptr;
    double part = 0.0;
    double contribution = 0.0;
    std::optional<double> stiffness;
};
std::vector<DominatesLine> term_dominates(const std::vector<TermMoment> &moments, const std::string &source, TermQuantity by, double least);

// Whether two runs' tables of one window can be ranked on a common basis (design D17): only where both directions are
// recorded, neither is a fallback, and they differ by at most 10 degrees. Otherwise each run is read in its own axes.
struct DirectionCheck
{
    bool comparable = false;
    std::optional<double> angle_deg; // between the two directions, where both are recorded
    std::string why;                 // why not comparable: "not recorded", "fallback", "differ by more than 10 degrees"
};
inline constexpr double kCommonBasisMaxDeg = 10.0;
DirectionCheck term_directions_agree(const TermMoment &a, const TermMoment &b);

// whether any source of the moments has the quantity (the fit's share rows have no stiffness)
bool term_quantity_recorded(const std::vector<TermMoment> &moments, TermQuantity by);

// the sources that occur in the moments, sorted
std::vector<std::string> term_sources(const std::vector<TermMoment> &moments);
