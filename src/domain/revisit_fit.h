#pragma once

// The revisit fit (change passage-fit-stage, design D1, D4, D8): a port of tools/revisit_fit.py's fit() as the chain
// calls it (no coarse tie, no free-space round, no withheld times): per level and update the corrected trajectory, the
// patches, the outside probe, the pairs, the held directions, every source's normal equations, the start's prior, the
// solve, the cap per knot (cap_scales), reversal damping (step_factor), the applied step; the levels, the stage's
// schedule through the rule (max_iterations, local_cap_s, reversal_damping), the fit's own stops; the readings of each
// update (update_reading, the term table, the pairs' cost on the same pairs) and of each level (leg_counts, the moves
// by stretch, counterpart_changes, the motion reading), the sigmas and the jumps at the end. Same constants, same rules,
// the same log lines.
//
// Not ported: the coarse tie and the free-space round (the chain turns both off), --hold, the memory guard (design D6:
// no result depends on the free memory), the returns followed through the updates (a random sample of numpy's), the
// sigma of far places (revisit_sigma.csv) and the end steps; the carry is revisit_carry (task 5.7).
//
// Also here: the state exchange's arrays (tools/revisit_fit.py write_state_file / read_state_file; the file itself is
// read and written by the infrastructure).

#include "revisit_pairs.h"
#include "revisit_patches.h"
#include "revisit_solve.h"
#include "revisit_terms.h"
#include "run_reporting.h"

#include <Eigen/Dense>

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

// ---- the state exchange's arrays ----------------------------------------------------------------------------------
struct RevisitStateArray
{
    char type = 'd';                  // 'd' float64, 'q' int64, 'i' int32, 'B' uint8
    std::vector<std::uint64_t> shape;
    std::vector<double> f;            // 'd'
    std::vector<std::int64_t> q;      // 'q', 'i', 'B' (widened)
    std::size_t size() const { return type == 'd' ? f.size() : q.size(); }
};

struct RevisitStateFile
{
    std::vector<std::pair<std::string, RevisitStateArray>> arrays; // in the file's order
    const RevisitStateArray *find(const std::string &name) const;
    void put(const std::string &name, std::vector<std::uint64_t> shape, std::vector<double> values);
    void put_int(const std::string &name, std::vector<std::uint64_t> shape, std::vector<std::int64_t> values, char type = 'q');
};

// the six sources of an update, in the Python's order (SOURCES)
inline constexpr std::array<const char *, 6> REVISIT_SOURCES{"pairs", "gyro", "accelerometer", "stations and ties", "other priors",
                                                               "the start's prior"};
// the term table's classes of pairs (PAIR_CLASSES)
inline constexpr std::array<const char *, 5> REVISIT_PAIR_CLASSES{"pairs within a pass", "pairs of another visit, vertical",
                                                                    "pairs of another visit, along", "pairs of another visit, sideways",
                                                                    "pairs of another visit, no axis"};
inline constexpr std::array<const char *, 3> REVISIT_AXES{"vertical", "along", "sideways"};

// place: the points in the world by their nodes' poses; the sensor's place per node
RevisitPlacedPoints revisit_place(const RevisitTrack &pose, const std::vector<std::int32_t> &node, const std::vector<Eigen::Vector3d> &xyz,
                                  const std::vector<double> &t);

// ---- what the fit is given ----------------------------------------------------------------------------------------
struct RevisitFitInputs
{
    RevisitTrack start;                                  // every node of the walk (the start the correction applies to)
    const std::vector<std::int32_t> *node = nullptr;     // the points of the ranges: their node,
    const std::vector<Eigen::Vector3d> *xyz = nullptr;   // their place in the node's frame,
    const std::vector<double> *t = nullptr;              // their time
    std::vector<std::pair<double, double>> ranges;
    const RevisitAlong *along = nullptr;                 // the stations (null: none)
    const RevisitInertial *inertial = nullptr;           // the IMU (null: no gyro, no accelerometer)
    std::optional<double> gauge_t;                       // the gauge's time (none: the first still moment in a range)
};

// a state to continue from (a saved or an exported one): the corrections, the gyro bias, the offset, and where an update
// of a level is assembled again, the level's iteration, reversal factor and last direction (design D29)
struct RevisitResume
{
    std::vector<Eigen::Vector3d> theta, u;
    std::vector<Eigen::Vector3d> bias;                   // taken when it has the bias knots' count
    std::optional<Eigen::Vector3d> offset;               // taken with the accelerometer term when finite
    std::optional<int> gauge;                            // the knot of the gauge (none: chosen as the fit chooses)
    int iteration = 0;                                   // 0-based: first_level starts at this update
    double factor = 1.0;
    std::vector<double> last_dir;                        // empty: none
};

struct RevisitFitOptions
{
    int first_level = 1, last_level = 5;
    const RevisitResume *resume = nullptr;
    bool one_update = false;                             // stop after the first update, its linear problem and the state after it kept (the port check)
    ProgressReporter *progress = nullptr;                // a checkpoint and progress after every update
    std::size_t progress_done = 0, progress_total = 0;   // the updates before this fit, and of the whole stage
};

// one update's linear problem, kept for the port check (design D8): the pairs, each source's normal equations and cost,
// the solved step, the cap's divisors, the factor and the applied step
struct RevisitUpdateParts
{
    int level = 0, iteration = 0;
    std::vector<std::array<std::int64_t, 4>> pair_a, pair_b; // knot interval and voxel of each pair's patches
    std::vector<double> pair_d, pair_weight;
    std::optional<std::array<std::array<long long, 2>, 3>> outside;
    std::array<RevisitNormal, 6> parts;
    std::array<Eigen::VectorXd, 6> gradients;
    std::array<double, 6> costs{};
    Eigen::VectorXd delta, div, step;
    double factor = 1.0;
    double seconds = 0.0;
};

// update_reading: what one update wanted and what it did
struct RevisitUpdateReading
{
    int level = 0, iteration = 0;
    double scale = 1.0, factor = 1.0, cap_m = 0.0;
    int over = 0;
    std::array<std::pair<double, double>, 4> wanted{};   // along, side, up, turn: (largest, its time)
    struct Top
    {
        double t, ratio;
        std::string what;
    };
    std::vector<Top> top;
    std::array<std::pair<double, double>, 6> cost{};     // per source: before, predicted after the step
    std::array<double, 6> after{};                       // per source the actual after (NaN: not read; the start's prior never)
    double pairs_after = 0.0;                            // the pairs' cost on the same pairs after the step
};

// a level's update as revisit_pairs.csv lists it
struct RevisitLevelStat
{
    int level = 0, iteration = 0;
    double voxel = 0.0, gate = 0.0;
    std::size_t pairs = 0, regated = 0;
    std::array<std::array<long long, 3>, 2> counts{};    // same pass / another visit x vertical, along, sideways
    std::optional<std::array<std::array<long long, 2>, 3>> outside;
    double median = 0.0, p90 = 0.0, step_m = 0.0, step_deg = 0.0, wanted_m = 0.0, wanted_deg = 0.0, factor = 1.0;
    double gyro_deg = 0.0, force_deg = 0.0;
    std::array<std::array<long long, 4>, 2> legs{};      // same, opposite: pairs, patches, voxels, views
};

// stretch_reading: a level's last moves per stretch of the walk
struct RevisitStretchMove
{
    double t0, t1, t;
    std::string verdict;
    double path_m, net_m, ratio, along_m, side_m, up_m, turn_deg;
    int updates;
};

struct RevisitLevelSettled
{
    int level = 0, iterations = 0;
    bool settled = false, damped = false;
    double step_m = 0.0, step_deg = 0.0, wanted_m = 0.0, wanted_deg = 0.0, factor = 1.0;
    std::vector<RevisitStretchMove> stretches;
    RevisitMotionReading reading{};
};

// the term table of one update (term_share): per stretch and term the share of the solved move
struct RevisitTermRows
{
    int level = 0, iteration = 0;
    double take = 1.0;
    std::vector<std::pair<double, double>> stretches;
    std::vector<std::string> names;
    std::vector<std::vector<std::array<double, 4>>> values; // [stretch][term]: along, side, up [m], turn [deg]
    std::vector<double> takes;                               // per stretch (the cap per knot), empty: `take`
};

struct RevisitJump
{
    double t, move_m, turn_deg;
    int level;
    double share;
};

struct RevisitFitResult
{
    std::string stopped;                                 // the fit's own stop (FitStopped), empty: it ran
    RevisitKnots knots;
    std::vector<Eigen::Vector3d> theta, u, bias, directions;
    std::vector<double> bias_t;
    std::optional<Eigen::Vector3d> offset;
    Eigen::Vector3d rw = Eigen::Vector3d::Zero();
    int gauge = 0;
    RevisitTrack pose;                                   // the start corrected inside the ranges (not carried)
    std::vector<std::array<double, 6>> sigma;            // per knot: translation vertical, along, sideways [m]; rotation about them [rad]
    std::vector<std::array<bool, 6>> weak;
    std::vector<Eigen::Vector3d> travel;
    std::vector<double> path;
    std::vector<bool> still;
    std::vector<RevisitLevelStat> levels;
    std::vector<RevisitLevelSettled> settled;
    std::vector<RevisitUpdateReading> updates;
    std::vector<RevisitTermRows> terms;
    std::vector<RevisitJump> jumps;
    RevisitMotionReading start_reading{};
    // per update every knot's wanted and applied move (translation, rotation; float, as the Python saves them), and the
    // gyro bias and the offset it started from
    struct Moves
    {
        std::vector<int> level, iteration;
        std::vector<std::vector<std::array<float, 6>>> wanted, applied;
        std::vector<std::vector<Eigen::Vector3d>> bias_before;
        std::vector<Eigen::Vector3d> offset_before;
    } moves;
    std::optional<RevisitUpdateParts> one;               // the kept update (options.one_update)
    std::size_t updates_run = 0;
};

// The fit. Its parallel loops run through `parallel`; every sum is reduced in a fixed order.
RevisitFitResult revisit_fit(const RevisitFitInputs &in, const RevisitRule &rule, const RevisitFitOptions &options,
                             const RevisitParallelFor &parallel, Logger &logger);

// ---- the parts of the readings, for their tests -------------------------------------------------------------------
// cap_scales: per knot the divisor so that no knot moves beyond the cap (cap_m, 3 deg)
Eigen::VectorXd revisit_cap_scales(const RevisitKnots &knots, const std::vector<Eigen::Vector3d> &du, const std::vector<Eigen::Vector3d> &dth,
                                   double cap_m, const RevisitRule &rule);
// step_factor: design D29's factor of the next update (last empty: the factor as given; a last of another length than
// `now`: std::invalid_argument)
double revisit_step_factor(double factor, const std::vector<double> &last, const std::vector<double> &now);
// stretch_reading: the moves (updates x knots x 6, translation then rotation) per stretch
std::vector<RevisitStretchMove> revisit_stretch_reading(const RevisitKnots &knots, const std::vector<Eigen::Vector3d> &travel,
                                                        const std::vector<std::vector<std::array<float, 6>>> &applied, const RevisitRule &rule);
// leg_counts: the pairs of another visit by the legs' directions (same, opposite): pairs, patches, voxels, views
std::array<std::array<long long, 4>, 2> revisit_leg_counts(const RevisitPatches &P, const RevisitPairs &pr, const RevisitTravel &travel,
                                                            const RevisitRule &rule);
// counterpart_changes: per knot the pairs of the last update with a patch there, and of them those the first did not have
struct RevisitPairList
{
    std::vector<std::array<std::int64_t, 8>> keys;      // both patches' knot interval and voxel, sorted
    std::vector<double> ta, tb;                         // in the pairs' order
};
RevisitPairList revisit_pair_list(const RevisitPatches &P, const RevisitPairs &pr);
std::pair<std::vector<double>, std::vector<double>> revisit_counterpart_changes(const RevisitPairList &first, const RevisitPairList &last,
                                                                                const RevisitKnots &knots);
// same_pair_cost: the pairs' cost with the points placed at X, on the same patches, normals and weights
double revisit_same_pair_cost(const std::vector<Eigen::Vector3d> &X, const RevisitPatches &P, const RevisitPairs &pr);
// a number as Python's format spec gives it (".1f", "+.3f", ".6g", "g", ".0f"; nan, inf as Python writes them)
std::string revisit_py_format(double v, const char *spec);
