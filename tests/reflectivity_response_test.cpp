// The response of the recorded reflectivity to range and angle (src/domain/reflectivity_response.h, change
// reflectivity-fitted-response, task 2.1): the same made-up surfaces and known answers as
// tests/test_reflectivity_response.py (the Python reference; its random numbers are its own).
#include <doctest/doctest.h>

#include "reflectivity.h"
#include "reflectivity_response.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <numeric>
#include <random>
#include <string>
#include <vector>

namespace rr = reflectivity_response;

namespace
{
constexpr double PI = 3.14159265358979323846;
constexpr double SAT = 5000.0;
constexpr double NEAR_M = 0.4, FAR_M = 8.0; // the ranges the made-up surfaces are seen from
constexpr double STEP_M = 1.5, STEP = 0.22; // the planted step: values below 1.5 m are multiplied by 0.22
constexpr int VIEWS = 12;
const float NO_ANGLE = std::numeric_limits<float>::quiet_NaN();

using Law = std::function<double(double)>;
double step_law(double r) { return r < STEP_M ? STEP : 1.0; }
double flat_law(double) { return 1.0; }
double cosine(double deg) { return std::cos(deg * PI / 180.0); }
double angle_law(double deg) { return std::pow(cosine(deg), 0.6); }

double uniform(std::mt19937 &rng, double a = 0.0, double b = 1.0) { return std::uniform_real_distribution<double>(a, b)(rng); }

// a range that falls in every bin between lo and hi alike
double even_range(std::mt19937 &rng, double lo, double hi)
{
    const std::vector<double> &e = rr::range_edges();
    const int first = int(std::lower_bound(e.begin(), e.end(), lo) - e.begin());
    const int last = int(std::upper_bound(e.begin(), e.end(), hi) - e.begin()) - 2;
    const int b = std::uniform_int_distribution<int>(first, last)(rng);
    return uniform(rng, e[b], e[b + 1]);
}

// bits of surface, each in a 5 cm voxel of its own, each seen VIEWS times; raw = round(level * laws * noise)
struct Surfaces
{
    struct Plan
    {
        int pieces = 50'000;
        Law range_law = step_law, angle = angle_law;
        std::function<double(std::mt19937 &)> level = [](std::mt19937 &r) { return 40.0 * std::pow(5.0, uniform(r)); };
        // the range of a view of a piece of this level at this angle
        std::function<double(std::mt19937 &, double level, double deg)> range = [](std::mt19937 &r, double, double) { return even_range(r, NEAR_M, FAR_M); };
        unsigned seed = 1;
        int first_cell = 0;
    };
    std::vector<Eigen::Vector3d> xyz;
    std::vector<unsigned short> raw;
    std::vector<float> range_m, incidence_deg;
    std::vector<double> level; // per piece

    explicit Surfaces(const Plan &p)
    {
        std::mt19937 rng(p.seed);
        std::normal_distribution<double> noise(0.0, 0.15);
        for (int k = 0; k < p.pieces; k++)
        {
            level.push_back(p.level(rng));
            const int cell = p.first_cell + k;
            for (int v = 0; v < VIEWS; v++)
            {
                const double deg = uniform(rng, 0.0, 80.0), r = p.range(rng, level.back(), deg);
                range_m.push_back(float(r));
                incidence_deg.push_back(std::min(float(deg), 79.999f));
                raw.push_back((unsigned short)std::lround(level.back() * p.range_law(r) * p.angle(deg) * std::exp(noise(rng))));
                xyz.emplace_back((cell % 1000 + 0.5) * rr::PIECE_M + uniform(rng, -0.01, 0.01), (cell / 1000 + 0.5) * rr::PIECE_M, 0.025);
            }
        }
    }
    void append(const Surfaces &o)
    {
        xyz.insert(xyz.end(), o.xyz.begin(), o.xyz.end());
        raw.insert(raw.end(), o.raw.begin(), o.raw.end());
        range_m.insert(range_m.end(), o.range_m.begin(), o.range_m.end());
        incidence_deg.insert(incidence_deg.end(), o.incidence_deg.begin(), o.incidence_deg.end());
    }
    double corrected(const ReflectivityResponse &r, std::size_t i) const { return raw[i] / std::exp(r.log_factor(range_m[i], incidence_deg[i])); }
};

ReflectivityResponse measure(const Surfaces &s)
{
    ResponseSamples samples(s.raw.size(), SAT);
    samples.add_chunk(s.xyz, s.raw, s.range_m, s.incidence_deg);
    return fit_reflectivity_response(samples);
}

double centre(const std::vector<double> &e, std::size_t k) { return (e[k] + e[k + 1]) / 2.0; }
long long count(const ResponseBins &b) { return std::count(b.measured.begin(), b.measured.end(), std::uint8_t(1)); }

// the largest relative error of a measured factor against the planted law, which is 1 at `at`
double worst_error(const ResponseBins &b, const std::vector<double> &edges, const Law &law, double at)
{
    double worst = 0.0;
    for (std::size_t k = 0; k < b.measured.size(); k++)
        if (b.measured[k])
            worst = std::max(worst, std::abs(std::exp(b.log_factor[k]) / (law(centre(edges, k)) / law(at)) - 1.0));
    return worst;
}
double worst_range_error(const ReflectivityResponse &r, const Law &law) { return worst_error(r.range, rr::range_edges(), law, 2.25); }
double worst_angle_error(const ReflectivityResponse &r, const Law &law) { return worst_error(r.angle, rr::angle_edges(), law, centre(rr::angle_edges(), 0)); }

double median(std::vector<double> v)
{
    std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
    return v[v.size() / 2];
}

// per piece the corrected values' mean beyond the step over that nearer than it; the median over the pieces
double both_sides(const ReflectivityResponse &r, const Surfaces &s)
{
    std::vector<double> ratios;
    for (std::size_t p = 0; p < s.raw.size(); p += VIEWS)
    {
        double near = 0.0, far = 0.0;
        int n_near = 0, n_far = 0;
        for (std::size_t i = p; i < p + VIEWS; i++)
            if (s.range_m[i] < STEP_M - 0.025)
                near += s.corrected(r, i), n_near++;
            else if (s.range_m[i] > STEP_M + 0.025)
                far += s.corrected(r, i), n_far++;
        if (n_near >= 2 && n_far >= 2)
            ratios.push_back((far / n_far) / (near / n_near));
    }
    return median(ratios);
}
} // namespace

TEST_CASE("reflectivity response: a planted step in range is found on both sides, and the angle's law beside it")
{
    const Surfaces s{Surfaces::Plan{}};
    const ReflectivityResponse r = measure(s);
    CHECK(count(r.range) > 100);
    CHECK(worst_range_error(r, step_law) < 0.05);
    CHECK(worst_angle_error(r, angle_law) < 0.05);
    CHECK(std::abs(both_sides(r, s) - 1.0) < 0.05);
    CHECK(std::abs(both_sides(ReflectivityResponse(), s) - 1.0) > 0.5); // uncorrected, the same reading sees the step
    CHECK_FALSE(r.use_cosine);
    CHECK(r.range.reference == "2-2.5 m");
    CHECK(r.angle.reference == "0-2.5 deg");
    CHECK(r.scatter_corrected < r.scatter_recorded);
    CHECK(r.last_round_moved < 0.01);
    CHECK(r.fit_points == (long long)s.raw.size());
}

TEST_CASE("reflectivity response: dark material seen mostly from near is not taken for a range effect")
{
    Surfaces::Plan plan;
    plan.pieces = 60'000;
    plan.seed = 3;
    plan.level = [](std::mt19937 &g) { return uniform(g) < 0.5 ? 40.0 : 160.0; };
    plan.range = [](std::mt19937 &g, double level, double)
    {
        const bool near = uniform(g) < (level < 80.0 ? 0.85 : 0.15);
        return near ? even_range(g, NEAR_M, STEP_M) : even_range(g, STEP_M, FAR_M);
    };
    const Surfaces s(plan);
    const ReflectivityResponse r = measure(s);
    CHECK(worst_range_error(r, step_law) < 0.05);
    CHECK(worst_angle_error(r, angle_law) < 0.05);
    std::vector<double> dark, bright;
    for (std::size_t i = 0; i < s.raw.size(); i++)
        (s.level[i / VIEWS] < 80.0 ? dark : bright).push_back(s.corrected(r, i));
    CHECK(std::abs(median(bright) / median(dark) / 4.0 - 1.0) < 0.05);
}

TEST_CASE("reflectivity response: range and angle going together are told apart on a floor seen from two heights")
{
    Surfaces::Plan plan;
    plan.pieces = 60'000;
    plan.seed = 13;
    plan.range_law = flat_law;
    plan.angle = cosine;
    plan.range = [](std::mt19937 &g, double, double deg) { return (uniform(g) < 0.5 ? 1.5 : 1.7) / cosine(deg); };
    const ReflectivityResponse r = measure(Surfaces(plan));
    CHECK(count(r.angle) > 24);
    CHECK(worst_angle_error(r, cosine) < 0.03);
    CHECK(count(r.range) > 20);
    CHECK(worst_range_error(r, flat_law) < 0.03);
}

TEST_CASE("reflectivity response: nothing to correct gives factors of 1")
{
    Surfaces::Plan plan;
    plan.seed = 4;
    plan.range_law = plan.angle = flat_law;
    const ReflectivityResponse r = measure(Surfaces(plan));
    CHECK(count(r.range) > 100);
    CHECK(count(r.angle) == 32);
    CHECK(worst_range_error(r, flat_law) < 0.03);
    CHECK(worst_angle_error(r, flat_law) < 0.03);
}

TEST_CASE("reflectivity response: a bin no surface connects is not measured and takes the nearest measured one's factor")
{
    Surfaces::Plan near, far;
    near.seed = 6;
    near.range_law = flat_law;
    near.range = [](std::mt19937 &g, double, double) { return even_range(g, NEAR_M, 6.0); };
    far.seed = 5;
    far.pieces = 20'000;
    far.first_cell = 100'000;
    far.range_law = [](double) { return 0.5; };
    far.range = [](std::mt19937 &g, double, double) { return even_range(g, 11.0, 13.5); };
    Surfaces s(near);
    s.append(Surfaces(far));
    const ReflectivityResponse r = measure(s);
    const int k = rr::bin_of(12.0, rr::range_edges()), empty = rr::bin_of(30.0, rr::range_edges());
    CHECK(r.range.fit_points[k] > rr::MIN_BIN_POINTS); // points enough, but no surface seen from nearer too
    CHECK_FALSE(r.range.measured[k]);
    CHECK(std::isnan(r.range.standard_error[k]));
    int last = 0;
    for (int b = 0; b < int(r.range.measured.size()); b++)
        last = r.range.measured[b] ? b : last;
    CHECK(rr::range_edges()[last + 1] < 6.01);
    CHECK(r.range.log_factor[k] == r.range.log_factor[last]); // not the planted 0.5
    CHECK(std::abs(std::exp(r.range.log_factor[k]) - 1.0) < 0.05);
    CHECK(r.range.points[empty] == 0);
    CHECK(r.range.log_factor[empty] == r.range.log_factor[last]);
}

TEST_CASE("reflectivity response: without surfaces seen from two ranges, or without points, the cosine is to be used")
{
    Surfaces::Plan plan;
    plan.seed = 7;
    double of_piece = 0.0;
    int view = 0;
    plan.range = [&](std::mt19937 &g, double, double)
    {
        if (view++ % VIEWS == 0)
            of_piece = even_range(g, NEAR_M, FAR_M);
        return of_piece;
    };
    const ReflectivityResponse r = measure(Surfaces(plan));
    CHECK(count(r.range) <= 1); // the anchor alone
    CHECK(r.measured_share < 0.05);
    CHECK(r.use_cosine);
    CHECK(r.reason.find("too few surfaces were seen from two ranges") != std::string::npos);

    const ReflectivityResponse none = fit_reflectivity_response(ResponseSamples(0, SAT));
    CHECK(none.use_cosine);
    CHECK(none.fit_points == 0);
    CHECK(none.log_factor(1.0, 10.0) == 0.0);
    CHECK(none.log_factor(5.0, NO_ANGLE) == 0.0);
}

TEST_CASE("reflectivity response: the same bits from one thread and from many")
{
    Surfaces::Plan plan;
    plan.pieces = 5'000;
    ResponseSamples samples(8 * 5'000 * VIEWS, SAT);
    for (unsigned c = 0; c < 8; c++)
    {
        plan.seed = 20 + c;
        const Surfaces s(plan);
        samples.add_chunk(s.xyz, s.raw, s.range_m, s.incidence_deg);
    }
    const auto serial = [](std::size_t n, const std::function<void(std::size_t)> &body)
    {
        for (std::size_t i = n; i-- > 0;) // and in another order
            body(i);
    };
    const ReflectivityResponse a = fit_reflectivity_response(samples), b = fit_reflectivity_response(samples, serial);
    CHECK(count(a.range) > 50);
    CHECK(a.range.log_factor == b.range.log_factor);
    CHECK(a.angle.log_factor == b.angle.log_factor);
    CHECK(a.range.measured == b.range.measured);
    CHECK(a.spread == b.spread);
    CHECK(a.scatter_corrected == b.scatter_corrected);
}

TEST_CASE("reflectivity response: above the cap whole pieces are drawn, the same ones for any order of the points")
{
    Surfaces::Plan plan;
    plan.pieces = 40'000;
    plan.seed = 8;
    Surfaces s(plan);
    const auto samples_of = [](const Surfaces &x)
    {
        ResponseSamples out(x.raw.size(), SAT, x.raw.size() / 4);
        out.add_chunk(x.xyz, x.raw, x.range_m, x.incidence_deg);
        return out;
    };
    const ResponseSamples whole = samples_of(s);
    std::reverse(s.xyz.begin(), s.xyz.end());
    std::reverse(s.raw.begin(), s.raw.end());
    std::reverse(s.range_m.begin(), s.range_m.end());
    std::reverse(s.incidence_deg.begin(), s.incidence_deg.end());
    const ResponseSamples turned = samples_of(s);
    CHECK(whole.share() == 0.25);
    const auto &sizes = whole.chunks()[0].piece_sizes;
    CHECK(std::all_of(sizes.begin(), sizes.end(), [](std::uint32_t n) { return n == VIEWS; }));
    CHECK(std::abs(double(sizes.size()) / plan.pieces - 0.25) < 0.02);
    CHECK(turned.chunks()[0].piece_sizes == sizes);
    const ReflectivityResponse a = fit_reflectivity_response(whole), b = fit_reflectivity_response(turned);
    double largest = 0.0;
    for (std::size_t k = 0; k < a.range.log_factor.size(); k++)
        largest = std::max(largest, std::abs(a.range.log_factor[k] - b.range.log_factor[k]));
    CHECK(largest < 1e-6);

    // another chunk draws other pieces; the numbers are tools/reflectivity_response.py's (drawn(chunk, key, 0.5))
    int other = 0;
    for (std::uint64_t key = 0; key < 1000; key++)
        other += rr::drawn(0, key, 0.5) != rr::drawn(1, key, 0.5);
    CHECK(other > 300);
}

TEST_CASE("reflectivity response: which points enter the fit")
{
    const std::vector<Eigen::Vector3d> xyz(13, Eigen::Vector3d::Constant(0.01));
    const std::vector<unsigned short> raw{10, 10, 10, 10, 10, 0, 150, 10, 10, 10, 10, 10, 10};
    const std::vector<float> range{1.0f, 0.2f, 70.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f};
    const std::vector<float> angle{NO_ANGLE, 10.0f, 10.0f, 85.0f, 10.0f, 10.0f, 10.0f, 10.0f, 10.0f, 10.0f, 10.0f, 10.0f, 10.0f};
    ResponseSamples s(13, 150.0);
    s.add_chunk(xyz, raw, range, angle);
    CHECK(s.chunks()[0].samples.size() == 7); // no angle, too near, too far, too grazing, 0 and saturated left out
    CHECK(s.points() == 13);
    CHECK(std::accumulate(s.range_points().begin(), s.range_points().end(), 0LL) == 11); // of all points: those in 0.3-60 m
}

TEST_CASE("reflectivity response: the lookup has no jump at a bin's edge and is held beyond the ends")
{
    const std::vector<double> &e = rr::range_edges(), &ae = rr::angle_edges();
    CHECK(e.size() == 165);
    CHECK(ae.size() == 33);
    ReflectivityResponse r;
    for (std::size_t k = 0; k + 1 < e.size(); k++)
        r.range.log_factor[k] = -0.3 * std::log(centre(e, k) / 2.25);
    for (std::size_t k = 0; k + 1 < ae.size(); k++)
        r.angle.log_factor[k] = std::log(angle_law(centre(ae, k)));
    const std::vector<double> &f = r.range.log_factor, &g = r.angle.log_factor;
    double jump = 0.0, at_centre = 0.0;
    for (std::size_t k = 1; k + 1 < e.size(); k++)
    {
        jump = std::max(jump, std::abs(r.log_factor(e[k] - 1e-9, NO_ANGLE) - r.log_factor(e[k] + 1e-9, NO_ANGLE)));
        at_centre = std::max(at_centre, std::abs(r.log_factor(centre(e, k), NO_ANGLE) - f[k]));
    }
    CHECK(jump < 1e-6);
    CHECK(at_centre < 1e-12);
    CHECK(r.log_factor(0.05, NO_ANGLE) == f.front());
    CHECK(r.log_factor(200.0, NO_ANGLE) == f.back());
    const auto at = [&](double deg) { return r.log_factor(2.25, deg) - r.log_factor(2.25, NO_ANGLE); };
    CHECK(at(78.75) == doctest::Approx(g[31]));
    CHECK(at(40.0) == doctest::Approx((g[15] + g[16]) / 2.0));
    CHECK(at(80.0) == doctest::Approx(g[31] + 0.5 * (g[31] - g[30])));
    CHECK(at(89.0) == at(80.0));
    CHECK(at(0.0) == doctest::Approx(g[0] - 0.5 * (g[1] - g[0])));
}

TEST_CASE("reflectivity response: the written value rounds half up, clips, and keeps a saturated one")
{
    ReflectivityResponse r;
    const auto all = [&](double factor) { std::fill(r.range.log_factor.begin(), r.range.log_factor.end(), std::log(factor)); };
    all(0.25);
    CHECK(r.written(3, 0.8, NO_ANGLE, 151) == 12);
    CHECK(r.written(150, 0.8, NO_ANGLE, 151) == 600);
    CHECK(r.written(151, 0.8, NO_ANGLE, 151) == 151);
    all(0.001);
    CHECK(r.written(100, 1.0, NO_ANGLE, 151) == 65535);
    all(8.0);
    CHECK(r.written(4, 1.0, NO_ANGLE, 151) == 1);
    CHECK(r.written(12, 1.0, NO_ANGLE, 151) == 2);
}

// A floor of 2 x 2 m at 1 cm seen in each pass from its own height: the step lies between the two. Through the whole
// normalizer, as save_result calls it.
TEST_CASE("reflectivity response: the normalizer writes the measured response, and the cosine's values where it has none")
{
    const auto normalized = [](bool fitted, double high)
    {
        std::vector<double> node_t;
        std::vector<Eigen::Affine3d> node_pose;
        std::vector<Eigen::Vector3d> xyz;
        std::vector<unsigned short> raw;
        std::vector<double> t;
        for (int pass = 0; pass < 8; pass++)
        {
            const Eigen::Vector3d origin(0.0, 0.0, pass % 2 ? high : 1.0);
            node_t.push_back(1.0 + pass);
            node_pose.push_back(Eigen::Affine3d(Eigen::Translation3d(origin)));
            for (int i = 0; i < 40'000; i++)
            {
                const Eigen::Vector3d p(0.01 * (i % 200) - 0.995, 0.01 * (i / 200) - 0.995, 0.0);
                const double r = (p - origin).norm();
                xyz.push_back(p);
                t.push_back(1.5 + pass);
                raw.push_back((unsigned short)std::lround(1000.0 * step_law(r) * origin.z() / r));
            }
        }
        ReflectivityParameters params;
        params.saturation_value = SAT;
        params.fitted_response = fitted;
        ReflectivityNormalizer n(params, SensorTrack(node_t, node_pose, Eigen::Vector3d::Zero()));
        n.add_to_grid(xyz);
        n.finish_grid();
        n.add_to_scale(xyz, raw, t);
        n.finish_scale();
        ReflectivityFields fields;
        n.apply(xyz, raw, t, fields);
        REQUIRE(n.response().has_value() == fitted);
        const bool used = fitted && !n.response()->use_cosine;
        // the median of the low pass over that of the high one
        std::vector<double> low, far;
        for (std::size_t i = 0; i < raw.size(); i++)
            (i / 40'000 % 2 ? far : low).push_back(raw[i]);
        return std::make_tuple(used, median(low) / median(far), raw);
    };
    const auto [used, ratio, values] = normalized(true, 2.2);
    CHECK(used);
    CHECK(std::abs(ratio - 1.0) < 0.05);
    const auto [cosine_used, cosine_ratio, cosine_values] = normalized(false, 2.2);
    CHECK_FALSE(cosine_used);
    CHECK(cosine_ratio < 0.5); // the cosine knows no range
}
