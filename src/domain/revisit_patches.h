#pragma once

// The revisit fit's patches (change passage-fit-stage, design D1, D4): a port of tools/revisit_fit.py's Rule (the
// constants the fit uses), LEVELS, Knots and form_patches / plane_of, with the same constants and the same arithmetic.
// The points of one voxel in one knot interval are a group; a group on a plane is a patch.

#include <Eigen/Dense>

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <utility>
#include <vector>

// tools/revisit_fit.py's Rule: the values the accepted chain fits with (passage_chain.py sets stay_from_stations,
// end_handle_s, free_space_round = False and tie_reach_m = 0 for every stage; the schedule's three stages set
// reversal_damping, local_cap_s and max_iterations). Only the constants of the ported parts.
struct RevisitRule
{
    double knot_s = 0.2;
    double voxel_m = 0.15;
    int min_points = 6;
    double planar_m = 0.025;
    double support_share = 0.15;
    double min_gap_s = 0.3;
    double same_pass_s = 5.0;
    double visit_gap_s = 12.0;
    double normal_deg = 25.0;
    double tangent_share = 0.75;
    double class_deg = 35.0;
    double region_s = 2.0;
    double gyro_span_s = 0.5;
    double motion_guard_s = 0.25;
    double motion_guard_ms = 20.0;
    double pair_sigma_m = 0.01;
    int max_iterations = 30;
    double settle_m = 0.002;
    double settle_deg = 0.01;
    int dense_max_unknowns = 12000;
    double local_cap_s = 0.0;
    bool reversal_damping = true;
    double gyro_arw_deg_sqrt_s = 0.0224;
    double gyro_scale = 0.005;
    double gyro_floor_deg = 0.02;
    double bias_sigma_deg_s = 0.5;
    double bias_knot_s = 10.0;
    double bias_rw_deg_s_sqrt_s = 0.005;
    double bias_rest_sigma_deg_s = 0.01;
    double rest_gyro_scatter_deg_s = 2.0;
    double rest_force_share = 0.025;
    double rest_turn_deg = 1.0;
    double rest_min_s = 3.0;
    double force_window_s = 2.0;
    double force_sigma_mps2 = 0.02;
    double force_independent_mps2 = 0.004;
    double accel_density_mps2_sqrt_hz = 0.0013;
    double force_offset_sigma_mps2 = 0.1;
    double force_guard_ms = 10.0;
    double still_min_s = 1.0;
    double step_sigma_m = 0.05;
    double step_sigma_deg = 0.05;
    double walk_acc_mps2 = 1.0;
    double station_sigma_max_m = 0.25;
    double gauge_sigma_m = 0.001;
    double gauge_sigma_deg = 0.01;
    double weak_ratio = 1.0;
    double beyond_factor = 3.0;
    double clear_ratio = 0.5;
    double held_ratio = 0.002;
    double stay_sigma_m = 0.3;
    double stay_sigma_deg = 2.0;
    bool stay_from_stations = true; // the chain's setting (the Python's default is False)
    double end_handle_s = 10.0;     // the chain's setting (the Python's default is 0)
    double piece_move_warn_m = 1.0;
    double piece_turn_warn_m = 0.10;
    double reach_m = 1.5;           // check: how far along the normal the other patch is looked for (the witness)
    int min_pairs = 20;             // the outside probe: fewer patches beyond the gate never stop the fit
    int min_voxels = 5;             // the witness: a direction whose pairs come from fewer distinct voxels is not judged
    double min_info = 5.0;          // the witness's displacement: an axis held by fewer facing patches is not measured
    bool term_table = true;         // per update and stretch of the walk the share of each term in the solved move
    double stretch_s = 2.0;         // the moves read per stretch of the walk of this length ...
    int stretch_updates = 4;        // ... over the last this many updates of a level
    double cycle_ratio = 0.5;       // back and forth where the net move is below this share of the distance moved
};

// LEVELS: (voxel as a multiple of voxel_m, gate along the normal [m])
inline constexpr std::array<std::pair<double, double>, 5> REVISIT_LEVELS{{{4.0, 1.5}, {2.0, 1.0}, {1.0, 1.0}, {1.0, 0.3}, {1.0, 0.1}}};

// runs body(i) for every i in [0, n), in any order and on any thread (the application hands its ParallelExecutor in);
// every result is gathered by index, so it does not depend on the order
using RevisitParallelFor = std::function<void(std::size_t n, const std::function<void(std::size_t)> &body)>;
RevisitParallelFor revisit_serial();

// Knots: every knot_s on the global time grid over the ranges; consecutive ids form a chain
struct RevisitKnots
{
    double ks = 0.2;
    std::vector<std::int64_t> ids;
    std::vector<double> time;
    std::vector<std::int64_t> lut; // id -> knot, -1 where none (ids[K-1] + 2 entries)
    std::vector<bool> next;        // knot q and q + 1 are neighbours in a chain
    std::vector<int> chain;
    int K() const { return static_cast<int>(ids.size()); }

    struct At
    {
        std::int64_t q0 = -1, q1 = -1; // -1 outside the knots
        double f = 0.0;                // the share of the second
    };
    At weights(double t) const;
};
RevisitKnots revisit_knots(const std::vector<std::pair<double, double>> &ranges, double ks);

// the placed points: world positions, each point's node, the nodes' places (the sensor), the points' times
struct RevisitPlacedPoints
{
    std::vector<Eigen::Vector3d> X;
    std::vector<std::int32_t> node; // index into `sensor`
    std::vector<Eigen::Vector3d> sensor;
    const std::vector<double> *t = nullptr;
};

// form_patches: per group (in the order of the Python's np.unique over block and voxel) the centroid c, the normal n
// toward the sensor, its scatter sn, the in-plane spread, cnt, block, mean time tm, voxel index iv, ok (a patch), the
// moments about the voxel's centre m1, m2 (xx, xy, xz, yy, yz, zz) and the mean sensor place
struct RevisitPatches
{
    double voxel = 0.0;
    std::vector<Eigen::Vector3d> c, n, m1, sensor;
    std::vector<std::array<double, 6>> m2;
    std::vector<double> sn, spread, tm, cnt;
    std::vector<std::int64_t> block;
    std::vector<std::array<std::int64_t, 3>> iv;
    std::vector<std::uint8_t> ok;
    std::vector<std::int32_t> group; // per point its group (np.unique's inverse), in the points' order
    std::size_t size() const { return cnt.size(); }
};

struct RevisitPlane
{
    Eigen::Vector3d mean, normal;
    double sn = 0.0, spread = 0.0;
};
// plane_of: from moments about a common origin
RevisitPlane revisit_plane_of(double cnt, const Eigen::Vector3d &m1, const std::array<double, 6> &m2);

RevisitPatches revisit_form_patches(const RevisitPlacedPoints &points, const RevisitRule &rule, double voxel);
