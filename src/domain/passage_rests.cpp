#include "passage_rests.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace
{
    constexpr double RAD_TO_DEG = 180.0 / 3.14159265358979323846;

    // the value as the recording holds it: the stored value divided by its axis's scale (an axis with scale 1.0 untouched,
    // as ImuCalibration does)
    Eigen::Vector3d unscaled(const Eigen::Vector3f &stored, const Eigen::Vector3d &scale)
    {
        Eigen::Vector3d g;
        for (int a = 0; a < 3; a++)
            g[a] = scale[a] == 1.0 ? double(stored[a]) : double(stored[a]) / scale[a];
        return g;
    }

    // numpy's std (population, ddof = 0) of one column
    template <typename Get>
    double population_std(std::size_t s0, std::size_t s1, Get get)
    {
        const double n = double(s1 - s0);
        double mean = 0.0;
        for (std::size_t k = s0; k < s1; k++)
            mean += get(k);
        mean /= n;
        double sq = 0.0;
        for (std::size_t k = s0; k < s1; k++)
        {
            const double d = get(k) - mean;
            sq += d * d;
        }
        return std::sqrt(sq / n);
    }

    // numpy's median: the middle value, or the mean of the two middle values
    double median_of(std::vector<double> v)
    {
        const std::size_t n = v.size();
        std::nth_element(v.begin(), v.begin() + n / 2, v.end());
        const double hi = v[n / 2];
        if (n % 2 == 1)
            return hi;
        const double lo = *std::max_element(v.begin(), v.begin() + n / 2);
        return 0.5 * (lo + hi);
    }

    std::string deg_s(const Eigen::Vector3d &rad_s)
    {
        std::ostringstream s;
        s << std::fixed << std::setprecision(4) << rad_s.x() * RAD_TO_DEG << " " << rad_s.y() * RAD_TO_DEG << " " << rad_s.z() * RAD_TO_DEG;
        return s.str();
    }

    std::string seconds_span(double t0, double t1)
    {
        std::ostringstream s;
        s << std::fixed << std::setprecision(1) << t0 << "-" << t1 << " s";
        return s.str();
    }
} // namespace

std::vector<StillBlock> still_blocks(const std::vector<double> &t, const std::vector<Eigen::Vector3d> &gyro,
                                     const std::vector<Eigen::Vector3d> &acc, const RestRule &rule)
{
    std::vector<StillBlock> out;
    if (t.empty())
        return out;
    // np.arange(t[0], t[-1] + block_s, block_s): ceil((stop - start) / step) edges, start + i * step
    const double start = t.front();
    const double stop = t.back() + rule.block_s;
    const std::size_t n_edges = std::size_t(std::ceil((stop - start) / rule.block_s));
    std::vector<double> edges(n_edges);
    std::vector<std::size_t> k(n_edges);
    for (std::size_t i = 0; i < n_edges; i++)
    {
        edges[i] = start + double(i) * rule.block_s;
        // np.searchsorted(t, edges), side left: the first sample at or after the edge
        k[i] = std::size_t(std::lower_bound(t.begin(), t.end(), edges[i]) - t.begin());
    }
    std::vector<double> size(acc.size());
    for (std::size_t j = 0; j < acc.size(); j++)
        size[j] = acc[j].norm();
    for (std::size_t i = 0; i + 1 < n_edges; i++)
    {
        const std::size_t s0 = k[i], s1 = k[i + 1];
        if (s1 - s0 < std::size_t(rule.min_block_samples))
        {
            out.push_back({edges[i], edges[i + 1], false});
            continue;
        }
        double gyro_std_deg = 0.0;
        for (int a = 0; a < 3; a++)
            gyro_std_deg = std::max(gyro_std_deg, population_std(s0, s1, [&](std::size_t j) { return gyro[j][a]; }) * RAD_TO_DEG);
        const double size_std = population_std(s0, s1, [&](std::size_t j) { return size[j]; });
        const double size_median = median_of(std::vector<double>(size.begin() + std::ptrdiff_t(s0), size.begin() + std::ptrdiff_t(s1)));
        const bool quiet = gyro_std_deg < rule.gyro_scatter_deg_s && size_std < rule.force_share * size_median;
        out.push_back({edges[i], edges[i + 1], quiet});
    }
    return out;
}

RestsFound find_gyro_rests(const Imu &imu, const Eigen::Vector3d &gyro_scale, const RestRule &rule)
{
    RestsFound found;
    if (imu.empty())
    {
        found.failure = "the recording has no IMU samples";
        return found;
    }
    std::vector<double> t(imu.size());
    std::vector<Eigen::Vector3d> gyro(imu.size()), acc(imu.size());
    for (std::size_t j = 0; j < imu.size(); j++)
    {
        t[j] = imu[j].timestamps.first - imu.front().timestamps.first;
        gyro[j] = unscaled(imu[j].gyro, gyro_scale);
        acc[j] = imu[j].acc.cast<double>();
    }
    found.blocks = still_blocks(t, gyro, acc, rule);

    std::optional<std::pair<double, double>> cur;
    for (const StillBlock &b : found.blocks)
    {
        if (b.still)
        {
            found.still_seconds += b.t1 - b.t0;
            cur = cur ? std::pair(cur->first, b.t1) : std::pair(b.t0, b.t1);
        }
        else if (cur)
        {
            found.runs.push_back(*cur);
            cur.reset();
        }
    }
    if (cur)
        found.runs.push_back(*cur);

    // the longest candidate, the first of equal length (Python's max)
    std::optional<std::pair<double, double>> s, e;
    for (const auto &r : found.runs)
    {
        const double len = r.second - r.first;
        if (len < rule.min_s)
            continue;
        if (r.first <= t.front() + rule.edge_s && (!s || len > s->second - s->first))
            s = r;
        if (r.second >= t.back() - rule.edge_s && (!e || len > e->second - e->first))
            e = r;
    }
    if (!s && !e)
    {
        std::ostringstream why;
        why << "no rest of at least " << rule.min_s << " s at the start or at the end of the recording (still seconds found: " << std::fixed
            << std::setprecision(0) << found.still_seconds << " s";
        if (!found.runs.empty())
        {
            why << "; runs of still seconds: ";
            for (std::size_t i = 0; i < found.runs.size() && i < 6; i++)
                why << (i ? ", " : "") << found.runs[i].first << "-" << found.runs[i].second << " s";
        }
        why << ")";
        found.failure = why.str();
        return found;
    }
    if (s && e && s->second >= e->first)
    {
        found.failure = "the start and the end rest overlap: no walk between them";
        return found;
    }
    const auto rest_of = [&](const std::pair<double, double> &r)
    {
        GyroRest rest{r.first, r.second, Eigen::Vector3d::Zero()};
        std::size_t n = 0;
        for (std::size_t j = 0; j < t.size(); j++)
            if (t[j] >= r.first && t[j] <= r.second)
            {
                rest.mean += gyro[j];
                n++;
            }
        rest.mean /= double(n);
        return rest;
    };
    if (s)
        found.start = rest_of(*s);
    if (e)
        found.end = rest_of(*e);
    return found;
}

Eigen::Vector3d rest_gyro_bias_at(const RestsFound &rests, double t)
{
    if (!rests.start || !rests.end)
        return rests.start ? rests.start->mean : rests.end->mean;
    const double mid0 = 0.5 * (rests.start->t0 + rests.start->t1);
    const double mid1 = 0.5 * (rests.end->t0 + rests.end->t1);
    const double w = std::clamp((t - mid0) / (mid1 - mid0), 0.0, 1.0);
    return rests.start->mean * (1.0 - w) + rests.end->mean * w;
}

bool remove_gyro_bias_from_rests(Imu &imu, const Eigen::Vector3d &gyro_scale, Logger &logger, const RestRule &rule)
{
    const RestsFound rests = find_gyro_rests(imu, gyro_scale, rule);
    if (!rests.failure.empty())
    {
        log_error(logger) << "gyro_bias_from_rests = true: " << rests.failure
                          << "; the gyro bias cannot be taken from the rests (the field procedure asks for a short rest at the start and the end). "
                             "The recording can be processed with gyro_bias_from_rests = false (the sensor's plain settings file); nothing is processed";
        return false;
    }
    const double length = imu.back().timestamps.first - imu.front().timestamps.first;
    const auto rest_text = [](const char *name, const std::optional<GyroRest> &r)
    { return std::string(name) + (r ? " " + seconds_span(r->t0, r->t1) + ", mean " + deg_s(r->mean) + " deg/s" : " NONE"); };
    log_info(logger) << "gyro bias from the rests (seconds from the first IMU sample, before the gyro scale): " << rest_text("start rest", rests.start)
                     << "; " << rest_text("end rest", rests.end) << "; recording " << std::fixed << std::setprecision(1) << length << " s";
    if (!rests.start || !rests.end)
        log_warning(logger) << "gyro bias from the rests: one rest only (" << (rests.start ? "start" : "end")
                            << "): its mean is subtracted everywhere, held constant; a drift of the bias during the walk is not followed";

    const double t0 = imu.front().timestamps.first;
    for (ImuSample &sample : imu)
    {
        const Eigen::Vector3d g = unscaled(sample.gyro, gyro_scale) - rest_gyro_bias_at(rests, sample.timestamps.first - t0);
        for (int a = 0; a < 3; a++)
            sample.gyro[a] = static_cast<float>(gyro_scale[a] == 1.0 ? g[a] : g[a] * gyro_scale[a]);
    }
    return true;
}
