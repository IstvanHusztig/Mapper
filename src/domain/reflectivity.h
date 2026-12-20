#pragma once

// The normalized reflectivity of the output clouds (change reflectivity-normalization, design D1-D4; the reference is
// tools/reflectivity.py, which this reproduces):
//   D1  the sensor's origin per point: the node at or before the point's time (the first node for earlier points), its
//       pose applied to the lever arm; the beam is the point minus that origin, the range its length;
//   D2  the normals: the cloud thinned to a voxel grid (the centroid per voxel), a PCA over the voxels within the
//       radius (the voxel itself included, distance <= radius); a voxel with fewer than min_neighbours such voxels or a
//       flatness (smallest eigenvalue over their sum) above the limit has no stable normal; each point takes its voxel's;
//   D3  normalized = raw / max(cos(incidence), cos(max incidence)) / (range / range_ref)^k (k = 0: no range factor),
//       scaled so that its median equals the raw median over the reliable points with incidence under near_normal_deg;
//       written rounded (half to even) and clipped to 0-65535;
//       With fitted_response the value is divided by the range and angle factors measured on the cloud itself instead
//       (reflectivity_response.h), for every point that is not saturated; where they cannot be measured, as above;
//   D4  marks: 0 reliable, 1 near, 2 grazing, 3 no stable normal, 4 retroreflected or saturated; the first that applies
//       in this order wins; a marked point keeps its raw value (with fitted_response only a saturated one).
// Every per-voxel and per-point result depends only on its own inputs, so the parallel loops give the same output for
// any number of threads.

#include "reflectivity_response.h"

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

struct ReflectivityParameters
{
    double min_range_m = 1.0;
    double max_incidence_deg = 75.0;
    double normal_radius_m = 0.10;
    double normal_voxel_m = 0.02;
    int min_neighbours = 10;      // voxels within the radius, itself included (not a setting; as the reference tool)
    double flatness_max = 0.05;
    double saturation_value = 151.0;
    double range_k = 0.0;
    double range_ref_m = 10.0;
    bool fitted_response = false;  // range and angle by the response measured on the cloud
    double near_normal_deg = 30.0; // incidence limit of the points the scale factor uses (not a setting)
    // positions and times as the merged LAZ stores them (coordinates quantized to this step with LASzip's rounding,
    // times through nanoseconds), so the computation sees the cloud as written, as the reference tool reads it; 0: as given
    double coordinate_quantum_m = 0.0001;
};

enum class ReflectivityMark : std::uint8_t
{
    Reliable = 0,
    Near = 1,
    Grazing = 2,
    NoStableNormal = 3,
    Saturated = 4
};
constexpr int REFLECTIVITY_MARK_COUNT = 5;
const char *reflectivity_mark_name(int mark);

// the extra fields of an output cloud, one entry per point
struct ReflectivityFields
{
    std::vector<std::uint16_t> raw_intensity;
    std::vector<float> range_m;
    std::vector<float> incidence_deg; // NaN without a stable normal
    std::vector<std::uint8_t> mark;
};

// D1: the sensor's origin at a time
class SensorTrack
{
public:
    // the nodes (any order; sorted by time here) and the lever arm in the node's frame. Times are taken through
    // nanoseconds ((t * 1e9) * 1e-9), as the written trajectory and point times give them back.
    SensorTrack(const std::vector<double> &times_s, const std::vector<Eigen::Affine3d> &poses, const Eigen::Vector3d &lever_arm);
    Eigen::Vector3d origin(double t_s) const;
    // before the first node or more than one node spacing (the median) after the last
    bool outside(double t_s) const;
    std::size_t size() const { return times_.size(); }

private:
    std::vector<double> times_;
    std::vector<Eigen::Vector3d> origins_;
    double spacing_ = 0.0;
};

// D2 on given voxel centroids
struct VoxelNormals
{
    std::vector<Eigen::Vector3d> normal; // unit, NaN where not stable
    std::vector<double> flatness;        // NaN where the covariance's trace is not positive
    std::vector<int> count;              // voxels within the radius, itself included
    std::vector<std::uint8_t> stable;
};
VoxelNormals voxel_normals(const std::vector<Eigen::Vector3d> &centroids, double radius_m, int min_neighbours, double flatness_max);

// D2: the thinned cloud, built chunk by chunk, then the normals
class NormalGrid
{
public:
    explicit NormalGrid(double voxel_m);
    void add(const std::vector<Eigen::Vector3d> &points);
    void finish(double radius_m, int min_neighbours, double flatness_max);
    // the stable normal of the voxel holding p (NaN if none, or if p is outside the grid's key range)
    Eigen::Vector3d normal_at(const Eigen::Vector3d &p) const;
    std::size_t voxel_count() const { return keys_.size(); }
    std::size_t stable_count() const { return stable_count_; }
    std::size_t out_of_range() const { return out_of_range_; }

private:
    double voxel_m_;
    struct Part
    {
        std::uint64_t key;
        Eigen::Vector3d sum;
        double count;
    };
    std::vector<Part> parts_;
    std::vector<std::uint64_t> keys_; // sorted
    std::vector<Eigen::Vector3d> normals_;
    std::size_t stable_count_ = 0;
    std::size_t out_of_range_ = 0;
};

// D3, D4 for one point
struct PointReflectivity
{
    double range_m = 0.0;
    double incidence_deg = 0.0; // NaN without a normal
    ReflectivityMark mark = ReflectivityMark::Reliable;
    double unscaled = 0.0;      // the normalized value before the global scale; the raw one for a marked point
};
PointReflectivity point_reflectivity(const Eigen::Vector3d &point, const Eigen::Vector3d &origin, const Eigen::Vector3d &normal,
                                     double raw, const ReflectivityParameters &p);
// the value written to `intensity`
std::uint16_t written_reflectivity(double raw, ReflectivityMark mark, double unscaled, double factor);
// median(raw) / median(unscaled); 1 when there is no point or the median of unscaled is not positive
double reflectivity_scale_factor(std::vector<double> raw, std::vector<double> unscaled, bool *measured = nullptr);

// The whole computation over a cloud given chunk by chunk, in three passes over the same points in the same order:
// add_to_grid (all chunks), finish_grid, add_to_scale (all chunks), finish_scale, apply (all chunks). A call takes one
// whole output chunk: the measured response compares points within a chunk.
class ReflectivityNormalizer
{
public:
    ReflectivityNormalizer(const ReflectivityParameters &params, SensorTrack track);
    void add_to_grid(const std::vector<Eigen::Vector3d> &world_points);
    void finish_grid();
    void add_to_scale(const std::vector<Eigen::Vector3d> &world_points, const std::vector<unsigned short> &intensity,
                      const std::vector<double> &timestamps_s);
    void finish_scale();
    // intensity in: raw, out: normalized; fields: the extra fields of these points
    void apply(const std::vector<Eigen::Vector3d> &world_points, std::vector<unsigned short> &intensity,
               const std::vector<double> &timestamps_s, ReflectivityFields &fields);
    double factor() const { return factor_; }
    // the measured response, after finish_scale; none without fitted_response
    const std::optional<ReflectivityResponse> &response() const { return response_; }
    const std::vector<long long> &marks() const { return marks_; }
    // the log line: every parameter, the normals, the scale factor and the share of each mark
    std::string summary() const;

private:
    std::vector<PointReflectivity> terms(const std::vector<Eigen::Vector3d> &world_points, const std::vector<unsigned short> &intensity,
                                         const std::vector<double> &timestamps_s) const;
    void add_to_response(const std::vector<Eigen::Vector3d> &world_points, const std::vector<unsigned short> &intensity,
                         const std::vector<PointReflectivity> &terms);
    ReflectivityParameters params_;
    SensorTrack track_;
    NormalGrid grid_;
    std::size_t points_ = 0;
    std::optional<ResponseSamples> samples_; // while the response is collected
    std::optional<ReflectivityResponse> response_;
    std::vector<double> nn_raw_, nn_unscaled_;
    double factor_ = 1.0;
    bool factor_measured_ = false;
    std::size_t scale_points_ = 0;
    double raw_median_ = 0.0;
    long long outside_ = 0;
    std::vector<long long> marks_ = std::vector<long long>(REFLECTIVITY_MARK_COUNT, 0);
};
