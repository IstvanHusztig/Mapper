#include "reflectivity.h"

#include <algorithm>
#include <cmath>
#include <execution>
#include <iomanip>
#include <limits>
#include <numeric>
#include <sstream>
#include <utility>

namespace
{
constexpr int KEY_BITS = 21;
constexpr std::int64_t KEY_HALF = std::int64_t(1) << (KEY_BITS - 1);
constexpr std::int64_t KEY_LIMIT = std::int64_t(1) << KEY_BITS;
constexpr double PI = 3.14159265358979323846;
const double NaN = std::numeric_limits<double>::quiet_NaN();

// the cell (grid origin 0, edge `size`) of p, offset into [0, 2^21) per axis; false outside that range
bool cell_of(const Eigen::Vector3d &p, double size, std::int64_t q[3])
{
    for (int a = 0; a < 3; a++)
    {
        const double f = std::floor(p[a] / size);
        if (!(f >= -double(KEY_HALF) && f < double(KEY_HALF))) // also false for NaN
            return false;
        q[a] = std::int64_t(f) + KEY_HALF;
    }
    return true;
}

std::uint64_t pack(const std::int64_t q[3])
{
    return (std::uint64_t(q[0]) << (2 * KEY_BITS)) | (std::uint64_t(q[1]) << KEY_BITS) | std::uint64_t(q[2]);
}

// runs body(begin, end) over [0, n) in blocks, in parallel; every index is handled by exactly one call
template <typename Body>
void parallel_blocks(std::size_t n, std::size_t block, Body body)
{
    std::vector<std::size_t> starts;
    for (std::size_t b = 0; b < n; b += block)
        starts.push_back(b);
    std::for_each(std::execution::par, starts.begin(), starts.end(),
                  [&](std::size_t b) { body(b, std::min(n, b + block)); });
}

// a time as written and read back: through nanoseconds
double via_ns(double t_s) { return (t_s * 1e9) * 1e-9; }

// a position as the merged LAZ stores it: LASzip's I32_QUANTIZE of (x - 0) / quantum, read back as X * quantum
Eigen::Vector3d as_written(const Eigen::Vector3d &p, double quantum)
{
    if (quantum <= 0.0)
        return p;
    Eigen::Vector3d q;
    for (int a = 0; a < 3; a++)
    {
        const double n = p[a] / quantum;
        q[a] = double(n >= 0.0 ? std::int64_t(n + 0.5) : std::int64_t(n - 0.5)) * quantum;
    }
    return q;
}

// np.median: the middle value, or the mean of the two middle values
double median(std::vector<double> &v)
{
    const std::size_t n = v.size();
    auto mid = v.begin() + n / 2;
    std::nth_element(v.begin(), mid, v.end());
    const double hi = *mid;
    if (n % 2)
        return hi;
    const double lo = *std::max_element(v.begin(), mid);
    return (lo + hi) / 2.0;
}
} // namespace

const char *reflectivity_mark_name(int mark)
{
    static const char *names[REFLECTIVITY_MARK_COUNT] = {"reliable", "near", "grazing", "no stable normal", "retroreflected or saturated"};
    return mark >= 0 && mark < REFLECTIVITY_MARK_COUNT ? names[mark] : "unknown";
}

// ---- D1 ----------------------------------------------------------------------------------------------------------------
SensorTrack::SensorTrack(const std::vector<double> &times_s, const std::vector<Eigen::Affine3d> &poses, const Eigen::Vector3d &lever_arm)
{
    std::vector<std::size_t> order(times_s.size());
    std::iota(order.begin(), order.end(), std::size_t(0));
    std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return times_s[a] < times_s[b]; });
    times_.reserve(order.size());
    origins_.reserve(order.size());
    for (std::size_t i : order)
    {
        times_.push_back(via_ns(times_s[i]));
        origins_.push_back(poses[i].linear() * lever_arm + poses[i].translation());
    }
    if (times_.size() > 1)
    {
        std::vector<double> d(times_.size() - 1);
        for (std::size_t i = 0; i + 1 < times_.size(); i++)
            d[i] = times_[i + 1] - times_[i];
        spacing_ = median(d);
    }
}

Eigen::Vector3d SensorTrack::origin(double t_s) const
{
    if (times_.empty())
        return Eigen::Vector3d::Constant(NaN);
    const auto it = std::upper_bound(times_.begin(), times_.end(), via_ns(t_s));
    const std::size_t i = it == times_.begin() ? 0 : std::size_t(it - times_.begin()) - 1;
    return origins_[i];
}

bool SensorTrack::outside(double t_s) const
{
    const double t = via_ns(t_s);
    return times_.empty() || t < times_.front() || t > times_.back() + spacing_;
}

// ---- D2 ----------------------------------------------------------------------------------------------------------------
VoxelNormals voxel_normals(const std::vector<Eigen::Vector3d> &C, double radius_m, int min_neighbours, double flatness_max)
{
    const std::size_t m = C.size();
    VoxelNormals out;
    out.normal.assign(m, Eigen::Vector3d::Constant(NaN));
    out.flatness.assign(m, NaN);
    out.count.assign(m, 0);
    out.stable.assign(m, 0);
    if (m == 0)
        return out;

    // the voxels by search cell (edge = radius): every neighbour within the radius is in the 27 cells around a voxel's
    std::vector<std::pair<std::uint64_t, std::uint32_t>> by_cell;
    by_cell.reserve(m);
    std::vector<std::uint8_t> in_range(m, 0);
    for (std::size_t i = 0; i < m; i++)
    {
        std::int64_t q[3];
        if (cell_of(C[i], radius_m, q))
        {
            by_cell.emplace_back(pack(q), std::uint32_t(i));
            in_range[i] = 1;
        }
    }
    std::sort(std::execution::par, by_cell.begin(), by_cell.end());
    std::vector<std::uint64_t> cell_keys;
    std::vector<std::size_t> cell_start;
    for (std::size_t k = 0; k < by_cell.size(); k++)
        if (k == 0 || by_cell[k].first != by_cell[k - 1].first)
        {
            cell_keys.push_back(by_cell[k].first);
            cell_start.push_back(k);
        }
    cell_start.push_back(by_cell.size());
    const double r2 = radius_m * radius_m;

    parallel_blocks(m, 4096, [&](std::size_t b0, std::size_t b1)
    {
        for (std::size_t i = b0; i < b1; i++)
        {
            if (!in_range[i])
                continue;
            std::int64_t q[3];
            cell_of(C[i], radius_m, q);
            int n = 0;
            Eigen::Vector3d s = Eigen::Vector3d::Zero();
            Eigen::Matrix3d ss = Eigen::Matrix3d::Zero();
            for (int dx = -1; dx <= 1; dx++)
                for (int dy = -1; dy <= 1; dy++)
                    for (int dz = -1; dz <= 1; dz++)
                    {
                        const std::int64_t c[3] = {q[0] + dx, q[1] + dy, q[2] + dz};
                        if (c[0] < 0 || c[1] < 0 || c[2] < 0 || c[0] >= KEY_LIMIT || c[1] >= KEY_LIMIT || c[2] >= KEY_LIMIT)
                            continue;
                        const std::uint64_t key = pack(c);
                        const auto it = std::lower_bound(cell_keys.begin(), cell_keys.end(), key);
                        if (it == cell_keys.end() || *it != key)
                            continue;
                        const std::size_t ci = std::size_t(it - cell_keys.begin());
                        for (std::size_t k = cell_start[ci]; k < cell_start[ci + 1]; k++)
                        {
                            const Eigen::Vector3d d = C[by_cell[k].second] - C[i]; // relative to the voxel itself
                            if (d.squaredNorm() <= r2)
                            {
                                n++;
                                s += d;
                                ss += d * d.transpose();
                            }
                        }
                    }
            out.count[i] = n;
            const Eigen::Vector3d mean = s / double(n);
            const Eigen::Matrix3d cov = ss / double(n) - mean * mean.transpose();
            Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(cov);
            const Eigen::Vector3d w = eig.eigenvalues(); // ascending
            const double tr = w.sum();
            out.flatness[i] = tr > 0.0 ? std::max(w[0], 0.0) / tr : NaN;
            if (n >= min_neighbours && out.flatness[i] <= flatness_max) // false for NaN
            {
                out.stable[i] = 1;
                out.normal[i] = eig.eigenvectors().col(0);
            }
        }
    });
    return out;
}

NormalGrid::NormalGrid(double voxel_m) : voxel_m_(voxel_m) {}

void NormalGrid::add(const std::vector<Eigen::Vector3d> &points)
{
    std::vector<std::pair<std::uint64_t, std::uint32_t>> keyed;
    keyed.reserve(points.size());
    for (std::size_t i = 0; i < points.size(); i++)
    {
        std::int64_t q[3];
        if (cell_of(points[i], voxel_m_, q))
            keyed.emplace_back(pack(q), std::uint32_t(i));
        else
            out_of_range_++;
    }
    std::sort(std::execution::par, keyed.begin(), keyed.end()); // by key, then point order within a voxel
    for (std::size_t k = 0; k < keyed.size(); k++)
    {
        if (k == 0 || keyed[k].first != keyed[k - 1].first)
            parts_.push_back({keyed[k].first, Eigen::Vector3d::Zero(), 0.0});
        parts_.back().sum += points[keyed[k].second];
        parts_.back().count += 1.0;
    }
}

void NormalGrid::finish(double radius_m, int min_neighbours, double flatness_max)
{
    // the chunks' parts by key, in chunk order within a key
    std::stable_sort(std::execution::par, parts_.begin(), parts_.end(), [](const Part &a, const Part &b) { return a.key < b.key; });
    std::vector<Eigen::Vector3d> sums;
    std::vector<double> counts;
    keys_.clear();
    for (std::size_t k = 0; k < parts_.size(); k++)
    {
        if (k == 0 || parts_[k].key != parts_[k - 1].key)
        {
            keys_.push_back(parts_[k].key);
            sums.push_back(Eigen::Vector3d::Zero());
            counts.push_back(0.0);
        }
        sums.back() += parts_[k].sum;
        counts.back() += parts_[k].count;
    }
    std::vector<Part>().swap(parts_);
    std::vector<Eigen::Vector3d> centroids(keys_.size());
    for (std::size_t i = 0; i < keys_.size(); i++)
        centroids[i] = sums[i] / counts[i];
    VoxelNormals vn = voxel_normals(centroids, radius_m, min_neighbours, flatness_max);
    normals_ = std::move(vn.normal);
    stable_count_ = std::size_t(std::count(vn.stable.begin(), vn.stable.end(), std::uint8_t(1)));
}

Eigen::Vector3d NormalGrid::normal_at(const Eigen::Vector3d &p) const
{
    std::int64_t q[3];
    if (!cell_of(p, voxel_m_, q))
        return Eigen::Vector3d::Constant(NaN);
    const std::uint64_t key = pack(q);
    const auto it = std::lower_bound(keys_.begin(), keys_.end(), key);
    if (it == keys_.end() || *it != key)
        return Eigen::Vector3d::Constant(NaN);
    return normals_[std::size_t(it - keys_.begin())];
}

// ---- D3, D4 ------------------------------------------------------------------------------------------------------------
PointReflectivity point_reflectivity(const Eigen::Vector3d &point, const Eigen::Vector3d &origin, const Eigen::Vector3d &normal,
                                     double raw, const ReflectivityParameters &p)
{
    PointReflectivity r;
    const Eigen::Vector3d beam = point - origin;
    r.range_m = beam.norm();
    const bool has_normal = normal.allFinite();
    double cos_inc = NaN;
    if (has_normal && r.range_m > 0.0)
        cos_inc = std::clamp(std::abs(normal.dot(beam)) / r.range_m, 0.0, 1.0);
    r.incidence_deg = std::acos(cos_inc) * (180.0 / PI);

    // the first that applies in this order wins: near, grazing, no stable normal, saturated
    if (r.range_m < p.min_range_m)
        r.mark = ReflectivityMark::Near;
    else if (has_normal && r.incidence_deg > p.max_incidence_deg)
        r.mark = ReflectivityMark::Grazing;
    else if (!has_normal)
        r.mark = ReflectivityMark::NoStableNormal;
    else if (raw >= p.saturation_value)
        r.mark = ReflectivityMark::Saturated;
    else
        r.mark = ReflectivityMark::Reliable;

    if (r.mark != ReflectivityMark::Reliable)
    {
        r.unscaled = raw;
        return r;
    }
    const double cos_floor = std::cos(p.max_incidence_deg * (PI / 180.0));
    r.unscaled = raw / std::max(std::isnan(cos_inc) ? 1.0 : cos_inc, cos_floor);
    if (p.range_k != 0.0)
        r.unscaled = r.unscaled / std::pow(std::max(r.range_m, 1e-9) / p.range_ref_m, p.range_k);
    return r;
}

std::uint16_t written_reflectivity(double raw, ReflectivityMark mark, double unscaled, double factor)
{
    const double v = mark == ReflectivityMark::Reliable ? std::nearbyint(unscaled * factor) : raw; // half to even, as np.rint
    return std::uint16_t(std::clamp(v, 0.0, 65535.0));
}

double reflectivity_scale_factor(std::vector<double> raw, std::vector<double> unscaled, bool *measured)
{
    if (measured)
        *measured = false;
    if (raw.empty() || unscaled.empty())
        return 1.0;
    const double mu = median(unscaled);
    if (!(mu > 0.0))
        return 1.0;
    if (measured)
        *measured = true;
    return median(raw) / mu;
}

// ---- the whole computation ---------------------------------------------------------------------------------------------
ReflectivityNormalizer::ReflectivityNormalizer(const ReflectivityParameters &params, SensorTrack track)
    : params_(params), track_(std::move(track)), grid_(params.normal_voxel_m)
{
}

void ReflectivityNormalizer::add_to_grid(const std::vector<Eigen::Vector3d> &world_points)
{
    std::vector<Eigen::Vector3d> written(world_points.size());
    for (std::size_t i = 0; i < world_points.size(); i++)
        written[i] = as_written(world_points[i], params_.coordinate_quantum_m);
    grid_.add(written);
}

void ReflectivityNormalizer::finish_grid() { grid_.finish(params_.normal_radius_m, params_.min_neighbours, params_.flatness_max); }

std::vector<PointReflectivity> ReflectivityNormalizer::terms(const std::vector<Eigen::Vector3d> &world_points,
                                                             const std::vector<unsigned short> &intensity,
                                                             const std::vector<double> &timestamps_s) const
{
    std::vector<PointReflectivity> out(world_points.size());
    parallel_blocks(world_points.size(), 16384, [&](std::size_t b0, std::size_t b1)
    {
        for (std::size_t i = b0; i < b1; i++)
        {
            const Eigen::Vector3d p = as_written(world_points[i], params_.coordinate_quantum_m);
            out[i] = point_reflectivity(p, track_.origin(timestamps_s[i]), grid_.normal_at(p), double(intensity[i]), params_);
        }
    });
    return out;
}

void ReflectivityNormalizer::add_to_scale(const std::vector<Eigen::Vector3d> &world_points, const std::vector<unsigned short> &intensity,
                                          const std::vector<double> &timestamps_s)
{
    const auto t = terms(world_points, intensity, timestamps_s);
    for (std::size_t i = 0; i < t.size(); i++)
    {
        if (track_.outside(timestamps_s[i]))
            outside_++;
        if (t[i].mark == ReflectivityMark::Reliable && t[i].incidence_deg < params_.near_normal_deg)
        {
            nn_raw_.push_back(double(intensity[i]));
            nn_unscaled_.push_back(t[i].unscaled);
        }
    }
}

void ReflectivityNormalizer::finish_scale()
{
    scale_points_ = nn_raw_.size();
    if (!nn_raw_.empty())
    {
        std::vector<double> r = nn_raw_;
        raw_median_ = median(r);
    }
    factor_ = reflectivity_scale_factor(std::move(nn_raw_), std::move(nn_unscaled_), &factor_measured_);
    nn_raw_ = {};
    nn_unscaled_ = {};
}

void ReflectivityNormalizer::apply(const std::vector<Eigen::Vector3d> &world_points, std::vector<unsigned short> &intensity,
                                   const std::vector<double> &timestamps_s, ReflectivityFields &fields)
{
    const auto t = terms(world_points, intensity, timestamps_s);
    const std::size_t n = t.size();
    fields.raw_intensity.resize(n);
    fields.range_m.resize(n);
    fields.incidence_deg.resize(n);
    fields.mark.resize(n);
    for (std::size_t i = 0; i < n; i++)
    {
        fields.raw_intensity[i] = intensity[i];
        fields.range_m[i] = float(t[i].range_m);
        fields.incidence_deg[i] = float(t[i].incidence_deg);
        fields.mark[i] = std::uint8_t(t[i].mark);
        marks_[int(t[i].mark)]++;
        intensity[i] = written_reflectivity(double(intensity[i]), t[i].mark, t[i].unscaled, factor_);
    }
}

std::string ReflectivityNormalizer::summary() const
{
    long long total = 0;
    for (long long c : marks_)
        total += c;
    std::ostringstream s;
    s << "reflectivity: parameters min_range_m " << params_.min_range_m << ", max_incidence_deg " << params_.max_incidence_deg
      << ", normal_radius_m " << params_.normal_radius_m << ", normal_voxel_m " << params_.normal_voxel_m << ", min_neighbours "
      << params_.min_neighbours << ", flatness_max " << params_.flatness_max << ", saturation_value " << params_.saturation_value
      << ", range_k " << params_.range_k << ", range_ref_m " << params_.range_ref_m << ", near_normal_deg " << params_.near_normal_deg
      << "; normals " << grid_.voxel_count() << " voxels, " << grid_.stable_count() << " stable";
    if (grid_.out_of_range())
        s << ", " << grid_.out_of_range() << " points beyond the voxel key's range";
    s << "; scale factor " << std::fixed << std::setprecision(6) << factor_ << std::defaultfloat;
    if (factor_measured_)
        s << " (raw median " << raw_median_ << " over " << scale_points_ << " points)";
    else
        s << " (NOT MEASURED: no reliable point under " << params_.near_normal_deg << " deg)";
    if (outside_)
        s << "; " << outside_ << " points outside the trajectory's time span";
    s << "; marks:";
    for (int k = 0; k < REFLECTIVITY_MARK_COUNT; k++)
        s << (k ? "," : "") << " " << k << " " << reflectivity_mark_name(k) << " " << marks_[k] << " (" << std::fixed << std::setprecision(2)
          << (total > 0 ? 100.0 * double(marks_[k]) / double(total) : 0.0) << " %)" << std::defaultfloat;
    return s.str();
}
