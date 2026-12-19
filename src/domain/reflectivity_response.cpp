#include "reflectivity_response.h"

#include "reflectivity_detail.h"

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <array>
#include <cmath>
#include <execution>
#include <iomanip>
#include <limits>
#include <numeric>
#include <optional>
#include <sstream>
#include <utility>

using namespace reflectivity_response;

namespace
{
constexpr double RANGE_FROM_M = 0.3, RANGE_FINE_TO_M = 3.0, RANGE_FINE_BIN_M = 0.025, RANGE_GROWTH = 1.1, RANGE_TO_M = 60.0;
constexpr double ANGLE_BIN_DEG = 2.5, ANGLE_TO_DEG = 80.0;
constexpr double REFERENCE_FROM_M = 2.0, REFERENCE_TO_M = 2.5;
constexpr int ROUNDS = 10;
constexpr double HUBER = 1.5;
const double NaN = std::numeric_limits<double>::quiet_NaN();

std::vector<double> made_range_edges()
{
    const int fine = int(std::lround((RANGE_FINE_TO_M - RANGE_FROM_M) / RANGE_FINE_BIN_M));
    std::vector<double> e;
    for (int k = 0; k < fine; k++)
        e.push_back(RANGE_FROM_M + RANGE_FINE_BIN_M * k);
    e.push_back(RANGE_FINE_TO_M);
    double w = RANGE_FINE_BIN_M;
    while (e.back() < RANGE_TO_M)
    {
        w *= RANGE_GROWTH;
        const double next = e.back() + w;
        e.push_back(next + 0.5 * w * RANGE_GROWTH >= RANGE_TO_M ? RANGE_TO_M : next); // no sliver as the last bin
    }
    return e;
}

std::vector<double> made_angle_edges()
{
    std::vector<double> e;
    for (int k = 0; k * ANGLE_BIN_DEG <= ANGLE_TO_DEG; k++)
        e.push_back(k * ANGLE_BIN_DEG);
    return e;
}

int range_bins() { return int(range_edges().size()) - 1; }
int angle_bins() { return int(angle_edges().size()) - 1; }
double centre(const std::vector<double> &edges, std::size_t k) { return (edges[k] + edges[k + 1]) / 2.0; }

// the two bin centres an angle lies between (the first of them) and its weight on the second; beyond the centres the
// line goes on to 0 and to 80 deg (weights outside 0-1), beyond those it is held
struct AngleKnots
{
    int first;
    double t;
};
AngleKnots angle_knots(double incidence_deg)
{
    const double u = (std::clamp(incidence_deg, 0.0, ANGLE_TO_DEG) - 0.5 * ANGLE_BIN_DEG) / ANGLE_BIN_DEG;
    const int first = std::clamp(int(std::floor(u)), 0, angle_bins() - 2);
    return {first, u - first};
}

// splitmix64's finalizer
std::uint64_t mix(std::uint64_t z)
{
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return z ^ (z >> 31);
}

std::vector<int> reference_range_bins()
{
    std::vector<int> bins;
    for (int k = 0; k < range_bins(); k++)
        if (const double c = centre(range_edges(), k); c >= REFERENCE_FROM_M && c < REFERENCE_TO_M)
            bins.push_back(k);
    return bins;
}

std::string shown(double v, int digits)
{
    std::ostringstream s;
    s << std::setprecision(digits) << v;
    return s.str();
}

std::string fixed(double v, int decimals)
{
    std::ostringstream s;
    s << std::fixed << std::setprecision(decimals) << v;
    return s.str();
}

// ---- the least squares -------------------------------------------------------------------------------------------------
// a sample's row in the unknowns (range bins, then angle centres)
struct Row
{
    std::array<int, 3> column;
    std::array<double, 3> weight;
};
Row row_of(const ResponseSamples::Sample &s)
{
    const AngleKnots a = angle_knots(s.incidence_deg);
    return {{int(s.range_bin), range_bins() + a.first, range_bins() + a.first + 1}, {1.0, 1.0 - a.t, a.t}};
}

double value_of(const Row &r, const Eigen::VectorXd &x)
{
    return r.weight[0] * x[r.column[0]] + r.weight[1] * x[r.column[1]] + r.weight[2] * x[r.column[2]];
}

struct NormalEquations
{
    Eigen::MatrixXd N;
    Eigen::VectorXd b;
    explicit NormalEquations(int m) : N(Eigen::MatrixXd::Zero(m, m)), b(Eigen::VectorXd::Zero(m)) {}
};

// adds pieces to the normal equations, each with its own level eliminated
class PieceSums
{
public:
    explicit PieceSums(NormalEquations &eq) : eq_(eq), per_unknown_(Eigen::VectorXd::Zero(eq.b.size())), seen_(eq.b.size(), 0) {}
    void add(const Row &r, double w, double y)
    {
        for (int i = 0; i < 3; i++)
        {
            const double wi = w * r.weight[i];
            eq_.b[r.column[i]] += wi * y;
            for (int j = 0; j < 3; j++)
                eq_.N(r.column[i], r.column[j]) += wi * r.weight[j];
            per_unknown_[r.column[i]] += wi;
            if (!seen_[r.column[i]])
            {
                seen_[r.column[i]] = 1;
                touched_.push_back(r.column[i]);
            }
        }
        w_ += w;
        wy_ += w * y;
    }
    void close_piece()
    {
        for (const int i : touched_)
        {
            const double share = per_unknown_[i] / w_;
            eq_.b[i] -= share * wy_;
            for (const int j : touched_)
                eq_.N(i, j) -= share * per_unknown_[j];
        }
        for (const int i : touched_)
        {
            per_unknown_[i] = 0.0;
            seen_[i] = 0;
        }
        touched_.clear();
        w_ = wy_ = 0.0;
    }

private:
    NormalEquations &eq_;
    Eigen::VectorXd per_unknown_; // of the piece: the sum of the weights times the rows' entries
    std::vector<char> seen_;
    std::vector<int> touched_;
    double w_ = 0.0, wy_ = 0.0;
};

struct Solution
{
    Eigen::VectorXd x;       // the minimum-norm solution
    Eigen::MatrixXd inverse; // the pseudo-inverse
    Eigen::MatrixXd free;    // the projector onto what the data do not determine
    int rank = 0;
};
Solution solve(const NormalEquations &eq)
{
    const Eigen::MatrixXd symmetric = (eq.N + eq.N.transpose()) / 2.0;
    const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eigen(symmetric);
    const Eigen::VectorXd lambda = eigen.eigenvalues(); // ascending
    const double least = 1e-10 * std::max(lambda[lambda.size() - 1], 1e-300);
    Solution s;
    s.rank = int((lambda.array() > least).count());
    const Eigen::MatrixXd V = eigen.eigenvectors().rightCols(s.rank);
    const Eigen::VectorXd inverse_lambda = lambda.tail(s.rank).cwiseInverse();
    s.inverse = V * inverse_lambda.asDiagonal() * V.transpose();
    s.free = Eigen::MatrixXd::Identity(lambda.size(), lambda.size()) - V * V.transpose();
    s.x = s.inverse * eq.b;
    return s;
}

// the bin the block's errors are taken against: with enough points, the fullest of the preferred ones, else the nearest
// to them; none: no bin has enough
std::optional<int> anchor_of(const std::vector<long long> &counts, const std::vector<int> &preferred)
{
    std::optional<int> best;
    for (const int k : preferred)
        if (counts[k] >= MIN_BIN_POINTS && (!best || counts[k] > counts[*best]))
            best = k;
    if (best)
        return best;
    const auto away = [&](int k) { return std::min(std::abs(k - preferred.front()), std::abs(k - preferred.back())); };
    for (int k = 0; k < int(counts.size()); k++)
        if (counts[k] >= MIN_BIN_POINTS && (!best || away(k) < away(*best)))
            best = k;
    return best;
}

// a block's values against its anchor; its first unknown is `first`. The bins not measured are not filled yet
void read_block(ResponseBins &block, const Solution &s, double sigma2, int first, std::optional<int> anchor)
{
    const std::size_t n = block.fit_points.size();
    block.log_factor.assign(n, 0.0);
    block.standard_error.assign(n, NaN);
    block.measured.assign(n, 0);
    if (!anchor)
        return;
    const int A = first + *anchor;
    for (std::size_t i = 0; i < n; i++)
    {
        const int k = first + int(i);
        if (!(s.free(k, k) - 2.0 * s.free(k, A) + s.free(A, A) < 1e-8))
            continue; // nothing connects the two
        const double variance = sigma2 * (s.inverse(k, k) - 2.0 * s.inverse(k, A) + s.inverse(A, A));
        block.standard_error[i] = std::sqrt(std::max(variance, 0.0));
        block.log_factor[i] = s.x[k] - s.x[A];
        block.measured[i] = block.fit_points[i] >= MIN_BIN_POINTS && block.standard_error[i] <= MAX_STANDARD_ERROR;
    }
}

// the bins not measured take the nearest measured bin's value (the lower one when two are as near)
void fill_unmeasured(ResponseBins &block)
{
    std::vector<int> known;
    for (int k = 0; k < int(block.measured.size()); k++)
        if (block.measured[k])
            known.push_back(k);
    for (int k = 0; k < int(block.measured.size()); k++)
        if (!block.measured[k])
        {
            const auto nearer = [&](int a, int b) { return std::abs(a - k) < std::abs(b - k); };
            const auto nearest = std::min_element(known.begin(), known.end(), nearer);
            block.log_factor[k] = nearest == known.end() ? 0.0 : block.log_factor[*nearest];
        }
}

// the largest change of a bin measured in both rounds; NaN when the measured bins are not the same ones
double largest_move(const ResponseBins &before, const ResponseBins &after)
{
    if (before.measured != after.measured)
        return NaN;
    double most = 0.0;
    for (std::size_t k = 0; k < after.measured.size(); k++)
        if (after.measured[k])
            most = std::max(most, std::abs(after.log_factor[k] - before.log_factor[k]));
    return most;
}

// The rounds over the samples. Every chunk's work is its own; the sums are joined in the chunks' order.
class Fit
{
public:
    Fit(const ResponseSamples &samples, const ForEachIndex &for_each)
        : chunks_(samples.chunks()), for_each_(for_each), first_(chunks_.size() + 1, 0)
    {
        for (std::size_t c = 0; c < chunks_.size(); c++)
        {
            first_[c + 1] = first_[c] + chunks_[c].samples.size();
            pieces_ += (long long)chunks_[c].piece_sizes.size();
        }
        residual_.assign(first_.back(), 0.0f);
    }
    long long points() const { return (long long)residual_.size(); }
    long long pieces() const { return pieces_; }
    double spread() const { return spread_; }

    NormalEquations linearize() const
    {
        const int m = range_bins() + angle_bins();
        std::vector<NormalEquations> parts(chunks_.size(), NormalEquations(m));
        for_each_(chunks_.size(), [&](std::size_t c)
        {
            PieceSums sums(parts[c]);
            for_each_piece(c, [&](std::size_t b, std::size_t e)
            {
                for (std::size_t i = b; i < e; i++)
                    sums.add(row_of(chunks_[c].samples[i]), weight(first_[c] + i), log_raw(c, i));
                sums.close_piece();
            });
        });
        NormalEquations all(m);
        for (const NormalEquations &p : parts)
        {
            all.N += p.N;
            all.b += p.b;
        }
        return all;
    }

    // the residuals of a solution, which give the next round's weights; returns the weighted variance
    double take_residuals(const Solution &s)
    {
        std::vector<double> sums(chunks_.size(), 0.0);
        for_each_(chunks_.size(), [&](std::size_t c)
        {
            std::vector<double> z;
            for_each_piece(c, [&](std::size_t b, std::size_t e)
            {
                z.clear();
                double w = 0.0, wz = 0.0;
                for (std::size_t i = b; i < e; i++)
                {
                    z.push_back(log_raw(c, i) - value_of(row_of(chunks_[c].samples[i]), s.x));
                    w += weight(first_[c] + i);
                    wz += weight(first_[c] + i) * z.back();
                }
                for (std::size_t i = b; i < e; i++)
                {
                    const double r = z[i - b] - wz / w;
                    sums[c] += weight(first_[c] + i) * r * r;
                    residual_[first_[c] + i] = float(r); // after its weight was used
                }
            });
        });
        std::vector<float> sizes(residual_.size());
        std::transform(std::execution::par, residual_.begin(), residual_.end(), sizes.begin(), [](float r) { return std::abs(r); });
        spread_ = 1.4826 * reflectivity_detail::median(sizes);
        return std::accumulate(sums.begin(), sums.end(), 0.0) / double(std::max(points() - pieces_ - s.rank, 1LL));
    }

    // one piece's values around their mean, pooled over the pieces, after taking the table off
    double scatter(const Eigen::VectorXd &table) const
    {
        std::vector<double> sums(chunks_.size(), 0.0);
        for_each_(chunks_.size(), [&](std::size_t c)
        {
            for_each_piece(c, [&](std::size_t b, std::size_t e)
            {
                const auto value = [&](std::size_t i) { return log_raw(c, i) - value_of(row_of(chunks_[c].samples[i]), table); };
                double mean = 0.0;
                for (std::size_t i = b; i < e; i++)
                    mean += value(i) / double(e - b);
                for (std::size_t i = b; i < e; i++)
                    sums[c] += (value(i) - mean) * (value(i) - mean);
            });
        });
        return std::sqrt(std::accumulate(sums.begin(), sums.end(), 0.0) / double(std::max(points() - pieces_, 1LL)));
    }

private:
    template <typename Body>
    void for_each_piece(std::size_t c, Body body) const
    {
        std::size_t b = 0;
        for (const std::uint32_t size : chunks_[c].piece_sizes)
        {
            body(b, b + size);
            b += size;
        }
    }
    double log_raw(std::size_t c, std::size_t i) const { return std::log(double(chunks_[c].samples[i].raw)); }
    // Huber's, from the round before; 1 in the first round and where the model meets the values exactly
    double weight(std::size_t i) const
    {
        const double limit = HUBER * spread_, r = std::abs(double(residual_[i]));
        return limit < 1e-9 || r <= limit ? 1.0 : limit / r;
    }

    const std::vector<ResponseSamples::Chunk> &chunks_;
    const ForEachIndex &for_each_;
    std::vector<std::size_t> first_; // of each chunk's samples in residual_
    std::vector<float> residual_;
    long long pieces_ = 0;
    double spread_ = 0.0;
};

void count_fit_points(ReflectivityResponse &r, const ResponseSamples &samples)
{
    for (const ResponseSamples::Chunk &chunk : samples.chunks())
        for (const ResponseSamples::Sample &s : chunk.samples)
        {
            r.range.fit_points[s.range_bin]++;
            r.angle.fit_points[bin_of(s.incidence_deg, angle_edges())]++;
        }
}

// the range factor 1 on average over the measured bins within the reference range, else at the anchor
void set_range_reference(ResponseBins &range, const std::vector<int> &reference, std::optional<int> anchor)
{
    double sum = 0.0;
    int n = 0;
    for (const int k : reference)
        if (range.measured[k])
        {
            sum += range.log_factor[k];
            n++;
        }
    const std::string wanted = shown(REFERENCE_FROM_M, 6) + "-" + shown(REFERENCE_TO_M, 6) + " m";
    if (n > 0)
    {
        for (double &f : range.log_factor)
            f -= sum / n;
        range.reference = wanted;
    }
    else if (anchor)
        range.reference = shown(range_edges()[*anchor], 4) + "-" + shown(range_edges()[*anchor + 1], 4) +
                          " m (no measured bin within " + wanted + ")";
}

void decide_use(ReflectivityResponse &r)
{
    long long in_measured = 0;
    for (std::size_t k = 0; k < r.range.measured.size(); k++)
        in_measured += r.range.measured[k] ? r.range.points[k] : 0;
    r.measured_share = double(in_measured) / double(std::max(r.points, 1LL));
    r.use_cosine = r.measured_share < MIN_MEASURED_SHARE;
    r.reason.clear();
    if (r.use_cosine)
        r.reason = "only " + fixed(100.0 * r.measured_share, 1) + " % of the points lie in measured range bins (at least " +
                   fixed(100.0 * MIN_MEASURED_SHARE, 0) + " % needed): too few surfaces were seen from two ranges";
}

// on the line through the values at the bins' centres, held beyond the first and the last
double interpolated(double x, const std::vector<double> &edges, const std::vector<double> &values)
{
    const std::size_t last = values.size() - 1;
    if (!(x > centre(edges, 0)))
        return values[0];
    if (x >= centre(edges, last))
        return values[last];
    std::size_t k = std::size_t(bin_of(x, edges));
    if (x < centre(edges, k))
        k--;
    const double a = centre(edges, k), b = centre(edges, k + 1);
    return values[k] + (values[k + 1] - values[k]) * (x - a) / (b - a);
}
} // namespace

namespace reflectivity_response
{
const std::vector<double> &range_edges()
{
    static const std::vector<double> edges = made_range_edges();
    return edges;
}

const std::vector<double> &angle_edges()
{
    static const std::vector<double> edges = made_angle_edges();
    return edges;
}

int bin_of(double value, const std::vector<double> &edges)
{
    if (!(value >= edges.front() && value < edges.back()))
        return -1;
    return int(std::upper_bound(edges.begin(), edges.end(), value) - edges.begin()) - 1;
}

bool drawn(std::size_t chunk, std::uint64_t voxel_key, double share)
{
    if (share >= 1.0)
        return true;
    const std::uint64_t h = mix(mix(voxel_key) ^ ((std::uint64_t(chunk) + 1) * 0x9E3779B97F4A7C15ull));
    return double(h >> 11) * 0x1p-53 < share;
}

void for_each_parallel(std::size_t n, const std::function<void(std::size_t)> &body)
{
    reflectivity_detail::parallel_blocks(n, 1, [&](std::size_t b, std::size_t) { body(b); });
}
} // namespace reflectivity_response

// ---- the samples -------------------------------------------------------------------------------------------------------
ResponseSamples::ResponseSamples(std::size_t total_points, double saturation_value, std::size_t most_points)
    : share_(std::min(1.0, double(most_points) / double(std::max<std::size_t>(total_points, 1)))), saturation_value_(saturation_value),
      range_points_(range_bins(), 0), angle_points_(angle_bins(), 0)
{
}

void ResponseSamples::add_chunk(const std::vector<Eigen::Vector3d> &points, const std::vector<unsigned short> &raw,
                                const std::vector<float> &range_m, const std::vector<float> &incidence_deg)
{
    const std::size_t chunk = chunks_.size();
    points_ += (long long)points.size();
    std::vector<std::pair<std::uint64_t, std::size_t>> kept; // (voxel, point)
    std::vector<std::int16_t> range_bin(points.size());
    for (std::size_t i = 0; i < points.size(); i++)
    {
        const int rb = bin_of(range_m[i], range_edges()), ab = bin_of(incidence_deg[i], angle_edges());
        range_bin[i] = std::int16_t(rb);
        if (rb >= 0)
            range_points_[rb]++;
        if (ab >= 0)
            angle_points_[ab]++;
        std::int64_t q[3];
        if (rb < 0 || ab < 0 || raw[i] == 0 || raw[i] >= saturation_value_ || !reflectivity_detail::cell_of(points[i], PIECE_M, q))
            continue;
        const std::uint64_t key = reflectivity_detail::pack(q);
        if (drawn(chunk, key, share_))
            kept.emplace_back(key, i);
    }
    std::sort(std::execution::par, kept.begin(), kept.end()); // no two entries are equal: one order

    Chunk out;
    for (std::size_t b = 0, e = 0; b < kept.size(); b = e)
    {
        while (e < kept.size() && kept[e].first == kept[b].first)
            e++;
        if (e - b < MIN_PIECE_POINTS)
            continue;
        for (std::size_t k = b; k < e; k++)
        {
            const std::size_t i = kept[k].second;
            out.samples.push_back({raw[i], range_bin[i], incidence_deg[i]});
        }
        out.piece_sizes.push_back(std::uint32_t(e - b));
    }
    out.samples.shrink_to_fit();
    chunks_.push_back(std::move(out));
}

// ---- the response ------------------------------------------------------------------------------------------------------
ReflectivityResponse::ReflectivityResponse() : spread(NaN), last_round_moved(NaN), scatter_recorded(NaN), scatter_corrected(NaN)
{
    const auto empty = [](ResponseBins &b, std::size_t n)
    {
        b.log_factor.assign(n, 0.0);
        b.standard_error.assign(n, NaN);
        b.measured.assign(n, 0);
        b.points.assign(n, 0);
        b.fit_points.assign(n, 0);
    };
    empty(range, range_bins());
    empty(angle, angle_bins());
}

double ReflectivityResponse::log_factor(double range_m, double incidence_deg) const
{
    const double f = interpolated(range_m, range_edges(), range.log_factor);
    if (std::isnan(incidence_deg))
        return f;
    const AngleKnots a = angle_knots(incidence_deg);
    return f + (1.0 - a.t) * angle.log_factor[a.first] + a.t * angle.log_factor[a.first + 1];
}

std::uint16_t ReflectivityResponse::written(double raw, double range_m, double incidence_deg, double saturation_value) const
{
    if (raw >= saturation_value)
        return std::uint16_t(raw);
    return std::uint16_t(std::clamp(std::floor(raw / std::exp(log_factor(range_m, incidence_deg)) + 0.5), 0.0, 65535.0));
}

std::vector<std::string> ReflectivityResponse::summary() const
{
    const auto measured_of = [](const ResponseBins &b)
    { return std::to_string(std::count(b.measured.begin(), b.measured.end(), std::uint8_t(1))) + " of " + std::to_string(b.measured.size()); };
    const std::string name = "reflectivity response: ";
    std::vector<std::string> lines;
    lines.push_back(name + std::to_string(fit_points) + " points in " + std::to_string(pieces) + " pieces of " + shown(PIECE_M, 6) + " m (of " +
                    std::to_string(points) + " points, share drawn " + fixed(share, 3) + "); measured " + measured_of(range) + " range bins, " +
                    measured_of(angle) + " angle bins; " + fixed(100.0 * measured_share, 1) + " % of the points in measured range bins");
    if (fit_points == 0)
        return lines;
    lines.push_back(name + "range factor 1 at " + range.reference + ", angle factor 1 at " + angle.reference + "; residual spread x" +
                    fixed(std::exp(spread), 3) + "; the last round moved the table by at most " + fixed(100.0 * last_round_moved, 2) + " %");
    lines.push_back(name + "one piece's values scatter x" + fixed(std::exp(scatter_recorded), 3) + " as recorded, x" +
                    fixed(std::exp(scatter_corrected), 3) + " corrected by the table (the fit's own points)");
    return lines;
}

ReflectivityResponse fit_reflectivity_response(const ResponseSamples &samples, const ForEachIndex &for_each)
{
    ReflectivityResponse r;
    r.points = samples.points();
    r.share = samples.share();
    r.range.points = samples.range_points();
    r.angle.points = samples.angle_points();
    Fit fit(samples, for_each);
    r.fit_points = fit.points();
    r.pieces = fit.pieces();
    if (r.fit_points == 0)
    {
        r.reason = "no piece of surface with enough points";
        return r;
    }
    count_fit_points(r, samples);
    const std::vector<int> reference = reference_range_bins();
    const std::optional<int> range_anchor = anchor_of(r.range.fit_points, reference), angle_anchor = anchor_of(r.angle.fit_points, {0});
    for (int round = 0; round < ROUNDS; round++)
    {
        const Solution s = solve(fit.linearize());
        const double sigma2 = fit.take_residuals(s);
        const ResponseBins range_before = r.range, angle_before = r.angle;
        read_block(r.range, s, sigma2, 0, range_anchor);
        read_block(r.angle, s, sigma2, range_bins(), angle_anchor);
        const double range_move = largest_move(range_before, r.range), angle_move = largest_move(angle_before, r.angle);
        if (!std::isnan(range_move) && !std::isnan(angle_move))
            r.last_round_moved = std::max(range_move, angle_move);
    }
    r.spread = fit.spread();
    set_range_reference(r.range, reference, range_anchor);
    if (angle_anchor)
        r.angle.reference = shown(angle_edges()[*angle_anchor], 6) + "-" + shown(angle_edges()[*angle_anchor + 1], 6) + " deg";
    fill_unmeasured(r.range);
    fill_unmeasured(r.angle);
    decide_use(r);
    Eigen::VectorXd table(range_bins() + angle_bins());
    table << Eigen::Map<const Eigen::VectorXd>(r.range.log_factor.data(), range_bins()),
        Eigen::Map<const Eigen::VectorXd>(r.angle.log_factor.data(), angle_bins());
    r.scatter_recorded = fit.scatter(Eigen::VectorXd::Zero(table.size()));
    r.scatter_corrected = fit.scatter(table);
    return r;
}
