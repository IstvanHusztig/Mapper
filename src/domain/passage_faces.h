#pragma once

// The faces across a blind stretch's direction (change passage-fit-stage, task 4.1; the method of
// passage-stations-and-standing-hold design D3), ported from tools/passage_stations.py with its constants: find_faces,
// near_faces, far_faces, _peaks, outline, middle_stats, and the local planes of tools/loop_fine_time.py (ft.patches) that
// near_faces looks for. The Python is the reference; a difference from it is a fault of this port.
//
// Also here, because the stations and the faces share them: the constants of the stations (PassageRule, the Python's
// Rule) and numpy's arithmetic as the reference uses it (passage_np: pairwise sums, the linear percentile, the median,
// interp, arange, Python's round to two places). Where numpy's order of a sum is known it is followed; where it calls
// BLAS or LAPACK (a matrix product, eigh, polyfit, solve) the results agree to rounding only, which matters only for a
// value that lies at a limit to the last bit.

#include <Eigen/Dense>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

// The constants of the stations (tools/passage_stations.py, class Rule), with the Python's values and names.
struct PassageRule
{
    // D2 blind stretches
    double weak_ratio = 0.05; // the readings rule's limit
    double axis_tolerance_deg = 20.0;
    double join_gap_s = 10.0;    // windows that are not weak inside a stretch (a look along the passage, a door)
    double min_stretch_s = 5.0;  // of weak windows
    double min_weak_share = 0.5; // of the stretch's windows
    double margin_s = 5.0;
    // D3 faces
    double normal_cos = 0.8660254; // a face's normal within 30 degrees of the direction
    double near_slice_s = 0.1;
    double near_max_m = 8.0;
    double near_voxel_m = 0.05;
    double min_face_m = 1.2; // nearer than this is the carrier
    int min_patches = 12;
    double far_slice_s = 0.5;
    double far_min_m = 6.0;
    int min_rays = 8;
    double contrast = 3.0; // a far face's bin against the bins 0.5-1.5 m on either side
    double bin_m = 0.1;
    double half_m = 0.15;
    double min_extent_m = 0.3;
    // D4 ties
    double epoch_s = 0.5;
    double match_m = 0.10;
    double group_gap_s = 1.0; // epochs this close are one view (a group), linked by continuity
    int min_faces = 2;        // faces that must agree between two groups
    double apart_m = 0.3;     // a competing shift differs by more than this
    double blocking = 0.6;    // a face this share of the passage's width and height may hide what is behind it
    // D26 (revisit-joint-fit): a face hides only in the sightline
    double sight_cell_m = 0.15;
    double sight_share = 0.5;
    double bridge_report_s = 3.0; // a placement this long between two stations is reported as bridged
    double walker_mps = 2.5;
    // D9: a join is not made when the placement with the joins made so far puts its shift this many sigma away
    double place_veto_sigma = 5.0;
    // round 2: what the rays down the middle of the passage say about a face
    double middle_share = 0.3;     // the middle: this share of the passage's width and height either side of the sensor
    double middle_slope = 0.05;    // ... widened by this per metre of distance
    double closed_cover = 0.6;     // a closed wall covers this share of the middle with its own returns
    int min_stop = 20;             // rays that end at a face, to call it closing or seen through
    double stop_share = 0.9;       // of the middle rays that reach a face, this share ends at it: it stops them
    double through_share = 0.5;    // this share goes on beyond it: it is seen through
    double end_beyond_share = 0.05; // a far end: the furthest face of its side, at most this share of its middle rays beyond
    double group_sigma_m = 0.03;   // a tie inside a group
    double tie_sigma_m = 0.05;     // a tie between groups, at least
    // D5 placement
    double grid_s = 0.1;
    double rest_sigma_m = 0.002; // per grid step
    double held_sigma_m = 0.02;
    double standing_sigma_m = 0.03;
    double walk_acc_mps2 = 1.0;
    double open_speed_relative_sigma = 0.2;
};

// numpy's arithmetic, as tools/passage_stations.py and tools/passage_chain.py use it
namespace passage_np
{
// numpy's sum over a contiguous array (pairwise summation: below 8 elements one after the other from 0, up to 128 in
// eight running sums, above that the two halves split at a multiple of 8)
double sum(const double *values, std::size_t n);
double sum(const std::vector<double> &values);
double mean(const std::vector<double> &values); // NaN for none
double median(std::vector<double> values);       // NaN for none
// np.percentile(values, q), the linear method (q in percent)
double percentile(std::vector<double> values, double q);
// np.std (the population's)
double std_dev(const std::vector<double> &values);
// three products added in the order numpy's matmul and einsum take them
inline double dot3(const Eigen::Vector3d &a, const Eigen::Vector3d &b)
{
    return (a.x() * b.x() + a.y() * b.y()) + a.z() * b.z();
}
// the size of a vector as np.linalg.norm(x, axis=1) takes it
inline double norm3(const Eigen::Vector3d &a)
{
    return std::sqrt((a.x() * a.x() + a.y() * a.y()) + a.z() * a.z());
}
// np.sign
inline double sign(double x)
{
    return x > 0.0 ? 1.0 : (x < 0.0 ? -1.0 : x);
}
// Python's round(x, 2): the double nearest to x written with two decimals, ties by the exact binary value
double round2(double x);
// np.arange(start, stop, step) for doubles: ceil((stop - start) / step) values start + i (start + step - start)
std::vector<double> arange(double start, double stop, double step);
// np.interp(x, xp, fp, left, right) for strictly increasing xp
double interp(double x, const std::vector<double> &xp, const std::vector<double> &fp, double left, double right);
inline double interp(double x, const std::vector<double> &xp, const std::vector<double> &fp)
{
    return interp(x, xp, fp, fp.front(), fp.back());
}
// np.searchsorted(v, x, side="left" | "right")
std::size_t searchsorted_left(const std::vector<double> &v, double x);
std::size_t searchsorted_right(const std::vector<double> &v, double x);
// np.radians
inline double radians(double deg)
{
    return deg * (3.141592653589793 / 180.0);
}
inline double degrees(double rad)
{
    return rad * (180.0 / 3.141592653589793);
}
} // namespace passage_np

// ---- the local planes (tools/loop_fine_time.py patches, with the stations' PATCH rule) ---------------------------------

// ft.Rule with across = 0.8660254 and neighbour_reach_m = 0.3 (passage_stations.PATCH)
struct PlanePatchRule
{
    int neighbours = 14;        // a patch's neighbourhood, itself included
    double reach_m = 0.3;       // the 14th neighbour nearer than this
    double flat = 0.12;         // l0 < flat l1
    double wide = 0.08;         // l1 > wide l2
    double across = 0.8660254;  // |normal . axis| >= across
};

// the indices into `points` of the points kept when thinned to voxels of side v: the first of each voxel, in input order
std::vector<std::size_t> passage_thin(const std::vector<Eigen::Vector3d> &points, double v);

// the indices into `points` of the patches' points (thinned to v first), in input order: the 14 nearest neighbours
// (itself included; ties at equal distance by index) all nearer than the reach, flat and wide enough, with the normal
// within the angle of the axis. Fewer than 16 kept points: none. (The fine-time step has the same rule with its own
// constants in loop_fine_time.cpp, fine_time_patches.)
std::vector<std::size_t> plane_patches(const std::vector<Eigen::Vector3d> &points, const Eigen::Vector3d &axis, double v,
                                       const PlanePatchRule &rule = {});

// ---- the faces ----------------------------------------------------------------------------------------------------------

// a face's outline: places in the plane across the direction (lateral, height about the sensor), float as the Python's
using PassageOutline = std::vector<Eigen::Vector2f>;

// the passage about the sensor: the 5-95 percentile width and height of the returns within 3 m
struct PassageSection
{
    double width = 0.0;
    double height = 0.0;
};

// one observation of a face in one slice (the Python's face dict)
struct SliceFace
{
    double t = 0.0;      // the slice's middle
    double d = 0.0;      // signed distance along the direction
    double mad = 0.0;
    int n = 0;
    double across = 0.0;   // the 10-90 percentile extent across
    double vertical = 0.0; // ... and in height
    bool far = false;      // kind "far", else "near"
    Eigen::Vector3d normal = Eigen::Vector3d::Zero(); // far faces: the plane's normal, towards the direction
    PassageOutline hit, through;
    int stop = 0, beyond = 0;
    double cover = 0.0;
};

// one face among signed distances of one side (_peaks); sel: the indices of its distances
struct PassagePeak
{
    double s = 0.0, mad = 0.0;
    int n = 0;
    double across = 0.0, vertical = 0.0;
    std::vector<std::size_t> sel;
};
std::vector<PassagePeak> passage_peaks(const std::vector<double> &s, const std::vector<double> &lat, const std::vector<double> &up,
                                       int min_count, const PassageRule &rule, const std::vector<double> *contrast_from = nullptr);

// what the rays down the middle say about a face at distance c on `side` (middle_stats)
struct MiddleStats
{
    int stop = 0, beyond = 0;
    double cover = 0.0;
};
MiddleStats passage_middle_stats(const std::vector<Eigen::Vector3d> &x, const Eigen::Vector3d &d, double side, double c,
                                 const std::vector<Eigen::Vector3d> &hit, const PassageSection *section, const PassageRule &rule);

// the outline of a face at distance c on `side` (outline): its own returns and where the rays beyond it crossed its plane
void passage_outline(const std::vector<Eigen::Vector3d> &hit, const std::vector<Eigen::Vector3d> &x, const Eigen::Vector3d &d, double side,
                     double c, const PassageRule &rule, PassageOutline &hit_out, PassageOutline &through_out);

// the first of every ceil(n / most) elements when there are more than `most` (_thin)
PassageOutline passage_thin_outline(const PassageOutline &q, std::size_t most);

// near_faces and far_faces of one slice of rotated rays; without a section the middle's statistics are zero. outlines =
// false leaves out the outlines and the middle's statistics (the first pass, which only reads the far faces' normals)
std::vector<SliceFace> passage_near_faces(const std::vector<Eigen::Vector3d> &x, const Eigen::Vector3d &d, const PassageRule &rule,
                                          const PassageSection *section = nullptr, bool outlines = true);
std::vector<SliceFace> passage_far_faces(const std::vector<Eigen::Vector3d> &x, const Eigen::Vector3d &d, const PassageRule &rule,
                                         const PassageSection *section = nullptr, bool outlines = true);

// find_faces: the near slices and the far slices of rotated rays at their times, sorted by (t, d). far_normals_only: the
// far faces without outlines and middle statistics, all that the first pass of run_stretch reads (refine_direction)
std::vector<SliceFace> passage_find_faces(const std::vector<Eigen::Vector3d> &points, const std::vector<double> &times, const Eigen::Vector3d &d,
                                          const PassageRule &rule, const PassageSection *section = nullptr, bool far_normals_only = false);
