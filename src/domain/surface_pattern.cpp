#include "surface_pattern.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <execution>
#include <limits>
#include <numeric>

namespace
{
    constexpr int local_mean_reach = 3;              // the mean taken off a cell: of the occupied cells in the 7 x 7 x 7 around it
    constexpr double chi_square_1_median = 0.455;    // the median of a chi-square of one degree
    constexpr int edge_layers = 3;                   // the box's outer layers count for less, the outermost nothing
    constexpr int fewest_cells = 3;                  // a correlation needs them

    using Cell = std::array<int, 3>;

    struct OccupiedCell
    {
        Cell at{};
        float value = 0.0f; // its mean less the mean around it
    };

    // the cells of a cube of the world's lattice; a flat field over them has size^3 entries
    struct Lattice
    {
        std::array<long long, 3> low{};
        int size = 0;
        double cell_m = 0.1;

        bool holds(const Cell &c) const
        {
            return c[0] >= 0 && c[1] >= 0 && c[2] >= 0 && c[0] < size && c[1] < size && c[2] < size;
        }
        std::size_t index(const Cell &c) const
        {
            return (std::size_t(c[0]) * std::size_t(size) + std::size_t(c[1])) * std::size_t(size) + std::size_t(c[2]);
        }
        std::size_t cells() const { return std::size_t(size) * std::size_t(size) * std::size_t(size); }
    };

    Lattice lattice_around(const Eigen::Vector3d &middle, double cell_m)
    {
        Lattice l;
        l.cell_m = cell_m;
        l.size = static_cast<int>(std::lround(surface_pattern_cut_m / cell_m));
        for (int a = 0; a < 3; a++)
            l.low[std::size_t(a)] = static_cast<long long>(std::floor(middle(a) / cell_m)) - l.size / 2;
        return l;
    }

    // the cell a point falls in; outside the lattice: a cell it does not hold
    Cell cell_of(const SurfacePoint &p, const Lattice &l)
    {
        const std::array<double, 3> v = {p.x, p.y, p.z};
        Cell c{};
        for (std::size_t a = 0; a < 3; a++)
        {
            const double i = std::floor(v[a] / l.cell_m) - double(l.low[a]);
            c[a] = i >= 0.0 && i < double(l.size) ? static_cast<int>(i) : -1;
        }
        return c;
    }

    // the mean of the occupied cells within local_mean_reach of a cell (itself too)
    double mean_around(const Cell &c, const Lattice &l, const std::vector<float> &mean)
    {
        double sum = 0.0, n = 0.0;
        const auto from = [](int v) { return std::max(v - local_mean_reach, 0); };
        const auto to = [&](int v) { return std::min(v + local_mean_reach, l.size - 1); };
        for (int i = from(c[0]); i <= to(c[0]); i++)
            for (int j = from(c[1]); j <= to(c[1]); j++)
                for (int k = from(c[2]); k <= to(c[2]); k++)
                    if (const float v = mean[l.index({i, j, k})]; !std::isnan(v))
                    {
                        sum += double(v);
                        n += 1.0;
                    }
        return sum / n;
    }

    // Makes the pictures of one search: the occupied cells with the mean around each taken off. Of the lattice's two million
    // cells only a few thousand hold points, so its fields are laid out once, and each picture visits and clears its own
    // cells only.
    class PictureMaker
    {
    public:
        explicit PictureMaker(const Lattice &lattice)
            : l(lattice), sum(l.cells(), 0.0), mean(l.cells(), std::numeric_limits<float>::quiet_NaN())
        {
        }

        // the cells in the lattice's order
        std::vector<OccupiedCell> operator()(const std::vector<SurfacePoint> &points)
        {
            std::vector<OccupiedCell> cells = occupied(points);
            for (const OccupiedCell &c : cells)
                mean[l.index(c.at)] = static_cast<float>(sum[l.index(c.at)] / double(mean[l.index(c.at)]));
            std::for_each(std::execution::par, cells.begin(), cells.end(),
                          [&](OccupiedCell &c) { c.value = static_cast<float>(double(mean[l.index(c.at)]) - mean_around(c.at, l, mean)); });
            for (const OccupiedCell &c : cells)
            {
                sum[l.index(c.at)] = 0.0;
                mean[l.index(c.at)] = std::numeric_limits<float>::quiet_NaN();
            }
            return cells;
        }

    private:
        // the cells the points fall in, their values summed in `sum` and counted in `mean`
        std::vector<OccupiedCell> occupied(const std::vector<SurfacePoint> &points)
        {
            std::vector<OccupiedCell> cells;
            for (const SurfacePoint &p : points)
            {
                const Cell c = cell_of(p, l);
                if (!l.holds(c))
                    continue;
                const std::size_t at = l.index(c);
                if (std::isnan(mean[at]))
                {
                    cells.push_back({c, 0.0f});
                    mean[at] = 0.0f;
                }
                sum[at] += double(p.value);
                mean[at] += 1.0f;
            }
            std::sort(cells.begin(), cells.end(), [](const OccupiedCell &a, const OccupiedCell &b) { return a.at < b.at; });
            return cells;
        }

        Lattice l;
        std::vector<double> sum;
        std::vector<float> mean; // while a picture is made: the count first, then the mean; NaN where no point fell
    };

    struct Agreement
    {
        int common = 0;
        double correlation = 0.0;
    };

    // the correlation of the window's cells, moved by a shift, with the reference's, over the cells both have
    Agreement agreement_at(const std::vector<OccupiedCell> &window, const std::vector<float> &reference, const Lattice &l, const Eigen::Vector3i &shift)
    {
        double n = 0.0, sa = 0.0, sb = 0.0, sab = 0.0, saa = 0.0, sbb = 0.0;
        for (const OccupiedCell &c : window)
        {
            const Cell at = {c.at[0] + shift(0), c.at[1] + shift(1), c.at[2] + shift(2)};
            if (!l.holds(at))
                continue;
            const float v = reference[l.index(at)];
            if (std::isnan(v))
                continue;
            const double a = double(c.value), b = double(v);
            n += 1.0;
            sa += a;
            sb += b;
            sab += a * b;
            saa += a * a;
            sbb += b * b;
        }
        Agreement out;
        out.common = static_cast<int>(n);
        if (out.common < fewest_cells)
            return out;
        const double va = saa - sa * sa / n, vb = sbb - sb * sb / n;
        if (va > 0.0 && vb > 0.0)
            out.correlation = (sab - sa * sb / n) / std::sqrt(va * vb);
        return out;
    }

    // How many cells count as one independent value, read from the box itself, whose shifts are mostly wrong (design D3).
    double cells_per_value(const ShiftScores &s)
    {
        std::vector<double> scatter(s.common.size());
        for (std::size_t k = 0; k < scatter.size(); k++)
            scatter[k] = double(s.common[k]) * s.correlation[k] * s.correlation[k];
        const auto middle = scatter.begin() + static_cast<std::ptrdiff_t>(scatter.size() / 2); // an odd number of shifts
        std::nth_element(scatter.begin(), middle, scatter.end());
        return std::max(*middle / chi_square_1_median, 1.0);
    }

    // L per shift (design D3): how much better "the window is the reference moved by this" explains the values than "they
    // are unrelated"
    std::vector<double> likelihoods(const ShiftScores &s, double cells_per_value)
    {
        std::vector<double> L(s.common.size());
        for (std::size_t k = 0; k < L.size(); k++)
        {
            const double r = std::clamp(s.correlation[k], 0.0, 0.999999);
            L[k] = double(s.common[k]) / (2.0 * cells_per_value) * -std::log1p(-r * r);
        }
        return L;
    }

    // the places that score at least surface_pattern_between_from of the best one
    std::vector<std::size_t> possible_rivals(const ShiftScores &whole)
    {
        const std::vector<double> L = likelihoods(whole, cells_per_value(whole));
        const double least = *std::max_element(L.begin(), L.end()) * surface_pattern_between_from * surface_pattern_between_from;
        std::vector<std::size_t> out;
        for (std::size_t k = 0; k < L.size(); k++)
            if (L[k] > 0.0 && L[k] >= least)
                out.push_back(k);
        return out;
    }

    std::vector<SurfacePoint> moved(std::vector<SurfacePoint> points, const Eigen::Vector3d &by)
    {
        for (SurfacePoint &p : points)
        {
            p.x += by.x();
            p.y += by.y();
            p.z += by.z();
        }
        return points;
    }

    int farthest_axis(const Eigen::Vector3i &v)
    {
        return v.cwiseAbs().maxCoeff();
    }

    Eigen::Matrix3d with_eigenvalues(const Eigen::Matrix3d &m, double low, double high)
    {
        const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> e(m);
        return e.eigenvectors() * e.eigenvalues().cwiseMax(low).cwiseMin(high).asDiagonal() * e.eigenvectors().transpose();
    }

    struct Peak
    {
        Eigen::Vector3d offset = Eigen::Vector3d::Zero(); // the peak from the best shift, within half a cell per axis [m]
        Eigen::Matrix3d covariance;                       // the inverse of its curvature, at most the cell's own spread
    };

    // a quadratic through L at the best shift and its neighbours in the box
    Peak peak_around(const SurfaceScores &s, const std::vector<double> &L, const Eigen::Vector3i &best)
    {
        const double cell_variance = s.cell_m * s.cell_m / 12.0;
        Peak peak;
        peak.covariance = cell_variance * Eigen::Matrix3d::Identity();
        std::vector<std::size_t> near;
        for (std::size_t k = 0; k < L.size(); k++)
            if (farthest_axis(s.shift(k) - best) <= 1)
                near.push_back(k);
        if (near.size() < 10)
            return peak;
        Eigen::MatrixXd A(static_cast<Eigen::Index>(near.size()), 10);
        Eigen::VectorXd y(static_cast<Eigen::Index>(near.size()));
        for (std::size_t r = 0; r < near.size(); r++)
        {
            const Eigen::Vector3d d = (s.shift(near[r]) - best).cast<double>() * s.cell_m;
            A.row(static_cast<Eigen::Index>(r)) << 1.0, d.x(), d.y(), d.z(), d.x() * d.x(), d.y() * d.y(), d.z() * d.z(), d.x() * d.y(), d.x() * d.z(), d.y() * d.z();
            y(static_cast<Eigen::Index>(r)) = L[near[r]];
        }
        // the least-norm answer where the box's edge leaves too few neighbours, as the prototype's lstsq
        const Eigen::VectorXd c = A.completeOrthogonalDecomposition().solve(y);
        Eigen::Matrix3d H;
        H << 2.0 * c(4), c(7), c(8), c(7), 2.0 * c(5), c(9), c(8), c(9), 2.0 * c(6);
        if (!(Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(-H).eigenvalues().minCoeff() > 0.0))
            return peak;
        peak.offset = (-H.inverse() * c.segment<3>(1)).cwiseMax(-s.cell_m / 2.0).cwiseMin(s.cell_m / 2.0);
        peak.covariance = with_eigenvalues((-H).inverse(), 0.0, cell_variance);
        return peak;
    }

    // L per whole shift as the best of the places looked at within half a cell of it. A place between the cells within
    // 1.5 cells of the best shift is that peak's own flank: it counts for the best shift and its neighbours only, never
    // for a rival's (counted as a rival 2 cells away it widened a right claim, and most of all a slightly smeared one).
    std::vector<double> best_between(const SurfaceScores &s, double cells_per_value, const Eigen::Vector3i &best_shift)
    {
        std::vector<double> best = likelihoods(s.at[0], cells_per_value);
        for (int h = 1; h < 8; h++)
        {
            const std::vector<double> L = likelihoods(s.at[std::size_t(h)], cells_per_value);
            const Eigen::Vector3i half(h >> 2 & 1, h >> 1 & 1, h & 1);
            for (std::size_t k = 0; k < L.size(); k++)
            {
                if (!(L[k] > 0.0))
                    continue; // not looked at
                const bool flank = farthest_axis(2 * (s.shift(k) - best_shift) + half) <= 3;
                // this place lies half a cell from the shift k and from its next ones along the axes of h
                for (int next = 0; next < 8; next++)
                {
                    const Eigen::Vector3i step(next >> 2 & 1, next >> 1 & 1, next & 1);
                    const Eigen::Vector3i to = s.shift(k) + step;
                    if ((step.array() <= half.array()).all() && to.maxCoeff() <= s.reach && !(flank && farthest_axis(to - best_shift) > 1))
                        best[s.index(to)] = std::max(best[s.index(to)], L[k]);
                }
            }
        }
        return best;
    }

    // how far the places lie that fit almost as well as the best one, about it (the rival rule, design D4): compared by
    // the square root of L, which is the correlation with the common cells counted; its own neighbours are left out
    Eigen::Matrix3d rival_spread(const SurfaceScores &s, const std::vector<double> &L, std::size_t best)
    {
        Eigen::Matrix3d sum = Eigen::Matrix3d::Zero();
        double weight = 1.0; // the best place itself
        for (std::size_t k = 0; k < L.size(); k++)
        {
            const Eigen::Vector3i away = s.shift(k) - s.shift(best);
            if (farthest_axis(away) <= 1)
                continue;
            const double ratio = std::sqrt(L[k] / std::max(L[best], 1e-6));
            const double t = std::clamp((ratio - surface_pattern_rival_low) / (surface_pattern_rival_high - surface_pattern_rival_low), 0.0, 1.0);
            const double w = t * t * (3.0 - 2.0 * t);
            const Eigen::Vector3d d = away.cast<double>() * s.cell_m;
            sum += w * d * d.transpose();
            weight += w;
        }
        return sum / weight;
    }

    // what exp(L) over the box says (design D4): how far the match stands above chance, counting every shift tried, and
    // the share of its mass away from the box's edge (the true place may lie outside)
    struct BoxReading
    {
        double reality = 0.0;
        double inside = 0.0;
    };

    BoxReading read_box(const SurfaceScores &s, const std::vector<double> &L, double best_likelihood)
    {
        double mass = 0.0, inside = 0.0;
        for (std::size_t k = 0; k < L.size(); k++)
        {
            const double m = std::exp(L[k] - best_likelihood);
            mass += m;
            inside += m * std::min(double(s.reach - farthest_axis(s.shift(k))) / edge_layers, 1.0);
        }
        const double log_odds = best_likelihood + std::log(mass) - std::log(double(L.size()));
        return {1.0 / (1.0 + std::exp(std::min(surface_pattern_log_e0 - log_odds, 700.0))), inside / mass};
    }

    // a covariance as information, less what the box alone would say, times a share; weaker than 1 m: nothing
    Eigen::Matrix3d information_of(const Eigen::Matrix3d &covariance, const SurfaceScores &s, double share)
    {
        const double box_variance = s.cell_m * s.cell_m * (double(s.side()) * s.side() - 1.0) / 12.0;
        const Eigen::Matrix3d gained = covariance.inverse() - Eigen::Matrix3d::Identity() / box_variance;
        const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> e(gained);
        Eigen::Vector3d w = e.eigenvalues().cwiseMax(0.0) * share;
        for (int a = 0; a < 3; a++)
            if (w(a) < 1.0 / (surface_pattern_weakest_sigma_m * surface_pattern_weakest_sigma_m))
                w(a) = 0.0;
        return e.eigenvectors() * w.asDiagonal() * e.eigenvectors().transpose();
    }
}

std::vector<SurfacePoint> surface_points(const std::vector<Point3Di> &points, const std::vector<Eigen::Affine3d> &poses,
                                         const SurfacePatternOptions &options)
{
    std::vector<SurfacePoint> out;
    out.reserve(points.size());
    for (const Point3Di &p : points)
    {
        const double range = p.point.norm();
        if (p.index_pose < 0 || static_cast<std::size_t>(p.index_pose) >= poses.size() || !(range >= options.min_range_m && range <= options.max_range_m))
            continue;
        const Eigen::Vector3d world = poses[static_cast<std::size_t>(p.index_pose)] * p.point;
        out.push_back({world.x(), world.y(), world.z(), p.intensity});
    }
    return out;
}

Eigen::Vector3i SurfaceScores::shift(std::size_t index) const
{
    const int n = side(), i = static_cast<int>(index);
    return {i / (n * n) - reach, i / n % n - reach, i % n - reach};
}

std::size_t SurfaceScores::index(const Eigen::Vector3i &shift) const
{
    const Eigen::Vector3i s = shift.array() + reach;
    return static_cast<std::size_t>((s(0) * side() + s(1)) * side() + s(2));
}

SurfaceScores search_surface_pattern(const std::vector<SurfacePoint> &window, const std::vector<SurfacePoint> &reference,
                                     const Eigen::Vector3d &middle, const SurfacePatternOptions &options)
{
    SurfaceScores scores;
    scores.cell_m = options.cell_m;
    scores.reach = static_cast<int>(std::lround(options.search_m / options.cell_m));
    const std::size_t shifts = std::size_t(scores.side()) * std::size_t(scores.side()) * std::size_t(scores.side());
    for (ShiftScores &s : scores.at)
    {
        s.common.assign(shifts, 0);
        s.correlation.assign(shifts, 0.0);
    }

    const Lattice lattice = lattice_around(middle, options.cell_m);
    std::vector<float> field(lattice.cells(), std::numeric_limits<float>::quiet_NaN());
    PictureMaker picture_of(lattice);
    for (const OccupiedCell &c : picture_of(reference))
        field[lattice.index(c.at)] = c.value;

    const auto look = [&](const std::vector<OccupiedCell> &cells, const std::vector<std::size_t> &places, ShiftScores &out)
    {
        std::for_each(std::execution::par, places.begin(), places.end(),
                      [&](std::size_t k)
                      {
                          const Agreement a = agreement_at(cells, field, lattice, scores.shift(k));
                          out.common[k] = a.common;
                          out.correlation[k] = a.correlation;
                      });
    };
    std::vector<std::size_t> all(shifts);
    std::iota(all.begin(), all.end(), std::size_t(0));
    look(picture_of(window), all, scores.at[0]);

    const std::vector<std::size_t> rivals = possible_rivals(scores.at[0]);
    for (std::size_t h = 1; h < 8; h++)
        look(picture_of(moved(window, 0.5 * options.cell_m * Eigen::Vector3d(h >> 2 & 1, h >> 1 & 1, h & 1))), rivals, scores.at[h]);
    return scores;
}

SurfacePatternMatch read_surface_pattern(const SurfaceScores &scores, const SurfacePatternOptions &options)
{
    SurfacePatternMatch match;
    const ShiftScores &whole = scores.at[0];
    if (whole.common.empty())
        return match;
    const double per_value = cells_per_value(whole);
    const std::vector<double> L = likelihoods(whole, per_value);
    const std::size_t best = static_cast<std::size_t>(std::max_element(L.begin(), L.end()) - L.begin());
    if (!(L[best] > 0.0))
        return match;
    const Eigen::Vector3i place = scores.shift(best);
    const Peak peak = peak_around(scores, L, place);
    const BoxReading box = read_box(scores, L, L[best]);
    match.shift = place.cast<double>() * scores.cell_m + peak.offset;
    match.reality = box.reality;
    match.correlation = whole.correlation[best];
    match.common_cells = whole.common[best];
    const Eigen::Matrix3d covariance = peak.covariance + rival_spread(scores, best_between(scores, per_value, place), best) +
                                       options.floor_sigma_m * options.floor_sigma_m * Eigen::Matrix3d::Identity();
    match.information = information_of(covariance, scores, box.reality * box.inside);
    return match;
}

double SurfacePatternMatch::sigma_along(const Eigen::Vector3d &unit) const
{
    const Eigen::Matrix3d guess = Eigen::Matrix3d::Identity() / (surface_pattern_weakest_sigma_m * surface_pattern_weakest_sigma_m);
    return std::sqrt(unit.dot((information + guess).inverse() * unit));
}
