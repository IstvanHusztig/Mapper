#include <doctest/doctest.h>

#include "memory_point_store.h"
#include "odometry_pipeline.h"
#include "passage_rests.h"
#include "recording_folder_source.h"
#include "serial_executor.h"
#include "truth_statistics.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

// The gyro bias from the rests (change passage-fit-stage, design D3), against tools/passage_chain.py's `rests` and
// `imu` steps (still_seconds, find_rests, corrected_gyro). Each case names the Python behaviour it mirrors.

namespace
{
    constexpr double PI = 3.14159265358979323846;

    class LinesLogger : public Logger
    {
    public:
        void write(LogLevel level, std::string_view message) override { lines.push_back({level, std::string(message)}); }
        bool has(LogLevel level, const std::string &text) const
        {
            for (const auto &l : lines)
                if (l.first == level && l.second.find(text) != std::string::npos)
                    return true;
            return false;
        }
        std::vector<std::pair<LogLevel, std::string>> lines;
    };

    // A made-up IMU signal: `rate_hz` samples from `t_first` [s] for `duration_s`; at rest where `rest(t)` (t from the
    // first sample) holds, else turning and shaking; the gyro carries `bias(t)` and white noise of `noise` rad/s.
    struct Signal
    {
        double rate_hz = 200.0;
        double duration_s = 32.0;
        double t_first = 0.0014;
        double noise = 0.002;
        std::function<bool(double)> rest;
        std::function<Eigen::Vector3d(double)> bias = [](double) { return Eigen::Vector3d(0.01, -0.02, 0.005); };
        Eigen::Vector3d gyro_scale = Eigen::Vector3d::Ones();
    };

    Eigen::Vector3d true_rate(const Signal &s, double t) { return s.rest(t) ? Eigen::Vector3d::Zero() : Eigen::Vector3d(0.5 * std::sin(2.0 * PI * 0.7 * t), 0.3 * std::cos(2.0 * PI * 0.9 * t), 0.8 * std::sin(2.0 * PI * 0.4 * t)); }

    Imu make_imu(const Signal &s, std::vector<Eigen::Vector3d> *raw_gyro = nullptr)
    {
        truth_stats::Rng rng(7);
        Imu imu;
        const int n = int(std::lround(s.duration_s * s.rate_hz));
        for (int j = 0; j < n; j++)
        {
            const double t = j / s.rate_hz;
            const Eigen::Vector3d g = true_rate(s, t) + s.bias(t) + s.noise * Eigen::Vector3d(rng.normal(), rng.normal(), rng.normal());
            Eigen::Vector3d a(0.0, 0.0, 1.0);
            a += s.rest(t) ? 0.002 * Eigen::Vector3d(rng.normal(), rng.normal(), rng.normal())
                           : Eigen::Vector3d(0.2 * std::sin(2.0 * PI * 1.8 * t), 0.1 * std::cos(2.0 * PI * 1.8 * t), 0.3 * std::sin(2.0 * PI * 3.6 * t));
            ImuSample sample;
            sample.timestamps = {s.t_first + t, 0.0};
            ImuCalibration calibration;
            calibration.gyro_scale = s.gyro_scale;
            for (int k = 0; k < 3; k++)
                sample.gyro[k] = calibration.gyro(k, g[k]);
            sample.acc = a.cast<float>();
            imu.push_back(sample);
            if (raw_gyro)
                raw_gyro->push_back(g);
        }
        return imu;
    }

    Eigen::Vector3d mean_gyro(const Imu &imu, double t0, double t1)
    {
        Eigen::Vector3d m = Eigen::Vector3d::Zero();
        int n = 0;
        for (const ImuSample &s : imu)
        {
            const double t = s.timestamps.first - imu.front().timestamps.first;
            if (t >= t0 && t <= t1)
            {
                m += s.gyro.cast<double>();
                n++;
            }
        }
        return m / n;
    }

    // a recording of these IMU samples and one point, for OdometryPipeline::load
    struct ImuOnlySource : RecordingSource
    {
        explicit ImuOnlySource(Imu samples) : imu(std::move(samples)) {}
        bool open(Logger &) override { return true; }
        std::size_t chunk_count() const override { return 1; }
        Imu read_imu(std::size_t, const ImuCalibration &, Logger &) override { return imu; }
        std::vector<Point3Di> read_points(std::size_t, const PointFilter &, Logger &) override
        {
            Point3Di p;
            p.timestamp = imu.back().timestamps.first;
            p.point = Eigen::Vector3d(3.0, 0.0, 0.0);
            return {p};
        }
        Imu imu;
    };

    struct NoPreview : PreviewSink
    {
        void calibration_validation(const std::vector<Point3Di> &, std::size_t, Logger &) override {}
        void window_cloud(std::size_t, const std::vector<Eigen::Vector3d> &, const std::vector<unsigned short> &, const std::vector<double> &) override {}
        std::string location() const override { return ""; }
    };

    struct NullProgress : ProgressReporter
    {
        void stage_started(RunStage) override {}
        void progress(std::size_t, std::size_t) override {}
        void checkpoint() override {}
    };

    // keeps the gyro [deg/s] the orientation filter is given
    struct GyroSeen : OrientationEstimator
    {
        explicit GyroSeen(std::vector<Eigen::Vector3d> &g) : gyro(g) {}
        void reset(AxesConvention, float) override {}
        void update(const Eigen::Vector3f &gyro_deg_s, const Eigen::Vector3f &, float) override { gyro.push_back(gyro_deg_s.cast<double>()); }
        Eigen::Quaternionf orientation() const override { return Eigen::Quaternionf::Identity(); }
        std::vector<Eigen::Vector3d> &gyro;
    };
} // namespace

TEST_CASE("passage rests: two rests with a drifting bias: each rest's mean, linear between the rests' middles")
{
    // corrected_gyro with two rests: w = clip((t - mid0) / (mid1 - mid0), 0, 1), bias = m0 (1 - w) + m1 w
    Signal s;
    s.rest = [](double t) { return t <= 6.0 || t >= 26.0; };
    // the return type is named: the sum itself is an Eigen expression that refers to its two vectors, gone after the return
    s.bias = [](double t) -> Eigen::Vector3d { return Eigen::Vector3d(0.01, -0.02, 0.005) + Eigen::Vector3d(0.004, 0.002, -0.006) * (t / 32.0); };
    Imu imu = make_imu(s);
    const Imu before = imu;

    const RestsFound r = find_gyro_rests(imu, s.gyro_scale);
    REQUIRE(r.failure.empty());
    REQUIRE(r.start);
    REQUIRE(r.end);
    // find_rests: runs of whole 1 s blocks from the first sample; the end rest ends at the block edge after the last sample
    CHECK(r.start->t0 == 0.0);
    CHECK(r.start->t1 == 6.0);
    CHECK(r.end->t0 == 26.0);
    CHECK(r.end->t1 == 32.0);
    // the rest's mean is the bias at its middle (a linear drift), within the rest's own noise (1200 samples)
    const double within = 5.0 * s.noise / std::sqrt(1200.0);
    CHECK((r.start->mean - s.bias(3.0)).cwiseAbs().maxCoeff() < within);
    CHECK((r.end->mean - s.bias(29.0)).cwiseAbs().maxCoeff() < within);
    // at the middle of the walk the bias is the mean of the two rests' means; constant outside the middles
    CHECK((rest_gyro_bias_at(r, 16.0) - 0.5 * (r.start->mean + r.end->mean)).norm() < 1e-15);
    CHECK((rest_gyro_bias_at(r, 1.0) - r.start->mean).norm() == 0.0);
    CHECK((rest_gyro_bias_at(r, 31.0) - r.end->mean).norm() == 0.0);

    LinesLogger log;
    REQUIRE(remove_gyro_bias_from_rests(imu, s.gyro_scale, log));
    // the corrected gyro's mean in each rest is zero within the rest's own noise (the bias moves within the second half
    // of each rest, between its middle and the other rest's)
    CHECK(mean_gyro(imu, 0.0, 6.0).cwiseAbs().maxCoeff() < within);
    CHECK(mean_gyro(imu, 26.0, 32.0).cwiseAbs().maxCoeff() < within);
    // every sample lost exactly the bias at its time
    double largest = 0.0;
    for (std::size_t j = 0; j < imu.size(); j++)
    {
        const double t = before[j].timestamps.first - before.front().timestamps.first;
        const Eigen::Vector3d expected = before[j].gyro.cast<double>() - rest_gyro_bias_at(r, t);
        largest = std::max(largest, (imu[j].gyro.cast<double>() - expected).cwiseAbs().maxCoeff());
    }
    CHECK(largest < 1e-7);
    // the timestamps and the accelerometer are not touched
    bool untouched = true;
    for (std::size_t j = 0; j < imu.size(); j++)
        untouched = untouched && imu[j].timestamps == before[j].timestamps && imu[j].acc == before[j].acc;
    CHECK(untouched);
    // the log gives each rest's times and mean; with two rests there is no one-rest line
    CHECK(log.has(LogLevel::Info, "start rest 0.0-6.0 s, mean "));
    CHECK(log.has(LogLevel::Info, "end rest 26.0-32.0 s, mean "));
    CHECK_FALSE(log.has(LogLevel::Warning, "one rest only"));
}

TEST_CASE("passage rests: one rest: its mean subtracted everywhere, and the log says the drift is not followed")
{
    // corrected_gyro with one rest (the other None): g - means[0] for every sample
    Signal s;
    s.duration_s = 20.0;
    s.rest = [](double t) { return t <= 6.0; };
    Imu imu = make_imu(s);
    const Imu before = imu;
    const RestsFound r = find_gyro_rests(imu, s.gyro_scale);
    REQUIRE(r.failure.empty());
    REQUIRE(r.start);
    CHECK_FALSE(r.end);
    CHECK(rest_gyro_bias_at(r, 0.0) == r.start->mean);
    CHECK(rest_gyro_bias_at(r, 19.0) == r.start->mean);

    LinesLogger log;
    REQUIRE(remove_gyro_bias_from_rests(imu, s.gyro_scale, log));
    bool constant = true;
    for (std::size_t j = 0; j < imu.size(); j++)
        constant = constant && imu[j].gyro == (before[j].gyro.cast<double>() - r.start->mean).cast<float>();
    CHECK(constant);
    CHECK(log.has(LogLevel::Info, "start rest 0.0-6.0 s, mean "));
    CHECK(log.has(LogLevel::Info, "end rest NONE"));
    CHECK(log.has(LogLevel::Warning, "one rest only (start)"));
    CHECK(log.has(LogLevel::Warning, "a drift of the bias during the walk is not followed"));
}

TEST_CASE("passage rests: no rest at either end: the step fails naming the setting, the still seconds and the setting off")
{
    // find_rests raises "no rest of at least 4 s at the start or at the end (runs of still seconds: ...)"; a rest in
    // the middle of the walk is not one of the ends
    Signal s;
    s.duration_s = 30.0;
    s.rest = [](double t) { return t >= 12.0 && t <= 17.0; };
    Imu imu = make_imu(s);
    const Imu before = imu;
    const RestsFound r = find_gyro_rests(imu, s.gyro_scale);
    CHECK_FALSE(r.start);
    CHECK_FALSE(r.end);
    CHECK(r.still_seconds == 5.0);
    REQUIRE(r.runs.size() == 1);
    CHECK(r.runs[0] == std::pair(12.0, 17.0));

    LinesLogger log;
    CHECK_FALSE(remove_gyro_bias_from_rests(imu, s.gyro_scale, log));
    CHECK(log.has(LogLevel::Error, "gyro_bias_from_rests = true: no rest of at least 4 s at the start or at the end"));
    CHECK(log.has(LogLevel::Error, "still seconds found: 5 s; runs of still seconds: 12-17 s"));
    CHECK(log.has(LogLevel::Error, "can be processed with gyro_bias_from_rests = false"));
    CHECK(log.has(LogLevel::Error, "nothing is processed"));
    // the samples are left as they were
    bool untouched = true;
    for (std::size_t j = 0; j < imu.size(); j++)
        untouched = untouched && imu[j].gyro == before[j].gyro;
    CHECK(untouched);
}

TEST_CASE("passage rests: a rest shorter than 4 s does not count")
{
    // find_rests keeps only runs with r[1] - r[0] >= REST_MIN_S
    Signal s;
    s.duration_s = 30.0;
    SUBCASE("a short start rest and a long end rest: the end rest alone")
    {
        s.rest = [](double t) { return t <= 3.0 || t >= 24.0; };
        const RestsFound r = find_gyro_rests(make_imu(s), s.gyro_scale);
        REQUIRE(r.failure.empty());
        CHECK_FALSE(r.start);
        REQUIRE(r.end);
        CHECK(r.end->t0 == 24.0);
        CHECK(r.end->t1 == 30.0);
        CHECK(r.runs.front() == std::pair(0.0, 3.0));
    }
    SUBCASE("both short: no rest")
    {
        s.rest = [](double t) { return t <= 3.0 || t >= 27.0; };
        const RestsFound r = find_gyro_rests(make_imu(s), s.gyro_scale);
        CHECK(r.failure.find("no rest of at least 4 s") == 0);
        CHECK(r.still_seconds == 6.0);
    }
}

TEST_CASE("passage rests: overlapping rests (one run over the whole recording) fail")
{
    // find_rests: "the start and the end rest overlap: no walk between them" when s[1] >= e[0]
    Signal s;
    s.duration_s = 8.0;
    s.rest = [](double) { return true; };
    Imu imu = make_imu(s);
    const RestsFound r = find_gyro_rests(imu, s.gyro_scale);
    CHECK(r.failure == "the start and the end rest overlap: no walk between them");
    LinesLogger log;
    CHECK_FALSE(remove_gyro_bias_from_rests(imu, s.gyro_scale, log));
    CHECK(log.has(LogLevel::Error, "gyro_bias_from_rests = true: the start and the end rest overlap"));
}

TEST_CASE("passage rests: a start rest begins within 3 s of the first sample, an end rest ends within 3 s of the last")
{
    // find_rests: start candidates r[0] <= t[0] + REST_EDGE_S, end candidates r[1] >= t[-1] - REST_EDGE_S
    Signal s;
    s.duration_s = 40.0;
    SUBCASE("a run from 2 s is the start rest; the 1 s run before it is too short")
    {
        s.rest = [](double t) { return t < 1.0 || (t >= 2.0 && t <= 8.0) || t >= 34.0; };
        const RestsFound r = find_gyro_rests(make_imu(s), s.gyro_scale);
        REQUIRE(r.failure.empty());
        REQUIRE(r.start);
        CHECK(r.start->t0 == 2.0);
        CHECK(r.start->t1 == 8.0);
        REQUIRE(r.end);
        CHECK(r.end->t0 == 34.0);
    }
    SUBCASE("runs from 4 s and up to 35 s are neither")
    {
        s.rest = [](double t) { return (t >= 4.0 && t <= 10.0) || (t >= 29.0 && t <= 35.0); };
        const RestsFound r = find_gyro_rests(make_imu(s), s.gyro_scale);
        CHECK(r.runs.size() == 2);
        CHECK_FALSE(r.start);
        CHECK_FALSE(r.end);
        CHECK(r.failure.find("no rest of at least 4 s") == 0);
    }
}

TEST_CASE("passage rests: a block with fewer than 10 samples is not still")
{
    // still_seconds: `if s1 - s0 < 10: not still`
    Signal s;
    s.rate_hz = 8.0;
    s.duration_s = 30.0;
    s.rest = [](double) { return true; };
    const RestsFound r = find_gyro_rests(make_imu(s), s.gyro_scale);
    CHECK(r.still_seconds == 0.0);
    CHECK(r.failure.find("no rest of at least 4 s") == 0);
}

TEST_CASE("passage rests: the rests are found and averaged on the gyro before gyro_scale, the bias removed in those units")
{
    // the chain reads the raw file (no gyro_scale) and dMapper reads its corrected copy with the scale: stored =
    // float(scale * (raw - bias))
    Signal s;
    s.rest = [](double t) { return t <= 6.0 || t >= 26.0; };
    s.gyro_scale = Eigen::Vector3d(1.0, 1.0, 1.004);
    std::vector<Eigen::Vector3d> raw;
    Imu imu = make_imu(s, &raw);
    const RestsFound r = find_gyro_rests(imu, s.gyro_scale);
    REQUIRE(r.start);
    REQUIRE(r.end);
    Eigen::Vector3d raw_mean = Eigen::Vector3d::Zero();
    int n = 0;
    const auto t_of = [&](std::size_t j) { return imu[j].timestamps.first - imu.front().timestamps.first; };
    for (std::size_t j = 0; j < raw.size(); j++)
        if (t_of(j) <= 6.0)
        {
            raw_mean += raw[j];
            n++;
        }
    raw_mean /= n;
    CHECK((r.start->mean - raw_mean).cwiseAbs().maxCoeff() < 1e-9);

    LinesLogger log;
    REQUIRE(remove_gyro_bias_from_rests(imu, s.gyro_scale, log));
    double largest = 0.0;
    for (std::size_t j = 0; j < imu.size(); j++)
    {
        const Eigen::Vector3d expected = (raw[j] - rest_gyro_bias_at(r, t_of(j))).cwiseProduct(s.gyro_scale);
        largest = std::max(largest, (imu[j].gyro.cast<double>() - expected).cwiseAbs().maxCoeff());
    }
    CHECK(largest < 1e-6);
}

TEST_CASE("passage rests: the load removes the gyro's bias once, by the rests or by the start-up step, never by both")
{
    // the first second stands 0.29 deg/s off the rest's mean, calm enough for the start-up step to take it for a bias
    Signal s;
    s.rest = [](double t) { return t <= 6.0; };
    s.bias = [](double t) { return Eigen::Vector3d(t < 1.0 ? 0.016 : 0.01, -0.02, 0.005); };
    OdometryConfig config;
    config.use_remove_imu_bias_from_first_stationary_scan = true;
    config.startup_gyro_bias_nr_samples = 200;
    SUBCASE("by the rests") { config.gyro_bias_from_rests = true; }
    SUBCASE("by the start-up step") { config.gyro_bias_from_rests = false; }

    LinesLogger log;
    NullProgress progress;
    std::vector<Eigen::Vector3d> seen;
    RunInputs inputs{std::make_unique<ImuOnlySource>(make_imu(s)), std::make_unique<MemoryPointStore>(), std::make_unique<NoPreview>()};
    RunServices services{std::make_unique<GyroSeen>(seen), std::make_unique<SerialExecutor>(), {}};
    OdometryPipeline pipeline(config, log, progress, std::move(inputs), std::move(services));
    pipeline.load(); // what follows the orientation step has no points to work with
    REQUIRE(seen.size() == pipeline.imu.size());
    REQUIRE(seen.size() == 6400);

    // what the orientation filter was not given of the samples as they stand after the rests' correction [deg/s]
    Eigen::Vector3d removed = Eigen::Vector3d::Zero(), first_second = Eigen::Vector3d::Zero();
    for (std::size_t j = 0; j < seen.size(); j++)
    {
        const Eigen::Vector3d kept = pipeline.imu[j].gyro.cast<double>() * 180.0 / PI;
        removed = removed.cwiseMax((kept - seen[j]).cwiseAbs());
        if (j < 200)
            first_second += seen[j] / 200.0;
    }
    if (config.gyro_bias_from_rests)
    {
        CHECK(removed.maxCoeff() < 1e-4);
        CHECK(mean_gyro(pipeline.imu, 0.0, 6.0).cwiseAbs().maxCoeff() < 1e-4); // and the rests' correction was made
    }
    else
    {
        CHECK(removed.x() == doctest::Approx(0.016 * 180.0 / PI).epsilon(0.05));
        CHECK(first_second.cwiseAbs().maxCoeff() < 0.05);
    }
}

// Task 3.2 of passage-fit-stage: recording 9's IMU, dMapper's rests against the chain's (rests.csv and the corrected
// copy of tools/passage_chain.py). Reads files of this workstation; run with
//   lidar_odometry_tests -tc="passage rests: recording 9*" --no-skip -s
TEST_CASE("passage rests: recording 9 against the chain" * doctest::skip())
{
    const std::filesystem::path raw_file = "C:/Users/User/Downloads/dLidar/raw data/livox/9/imu0001.csv";
    const std::filesystem::path chain = "C:/Users/User/Downloads/dLidar/experiments/passages/chain/portions/gate_m20";
    const std::filesystem::path copy_file = chain / "recording_two_rest" / "imu0001.csv";
    REQUIRE(std::filesystem::exists(raw_file));
    REQUIRE(std::filesystem::exists(copy_file));

    // the gyro columns as text doubles (as passage_chain.read_imu reads them)
    const auto gyro_columns = [](const std::filesystem::path &file)
    {
        std::ifstream in(file);
        std::string line;
        std::getline(in, line);
        std::istringstream head(line);
        std::vector<std::string> names;
        for (std::string w; head >> w;)
            names.push_back(w);
        const auto col = [&](const char *n) { return int(std::find(names.begin(), names.end(), n) - names.begin()); };
        const int cx = col("gyroX"), cy = col("gyroY"), cz = col("gyroZ");
        std::vector<Eigen::Vector3d> g;
        while (std::getline(in, line))
        {
            std::istringstream row(line);
            std::vector<std::string> f;
            for (std::string w; row >> w;)
                f.push_back(w);
            if (f.empty())
                continue;
            g.emplace_back(std::stod(f[cx]), std::stod(f[cy]), std::stod(f[cz]));
        }
        return g;
    };
    const std::vector<Eigen::Vector3d> raw_text = gyro_columns(raw_file);
    const std::vector<Eigen::Vector3d> copy_text = gyro_columns(copy_file);

    // rests.csv: start_t0,start_t1,end_t0,end_t1,length_s
    std::ifstream rests_csv(chain / "rests.csv");
    std::string header, values;
    std::getline(rests_csv, header);
    std::getline(rests_csv, values);
    std::vector<double> chain_times;
    std::stringstream vs(values);
    for (std::string f; std::getline(vs, f, ',');)
        chain_times.push_back(std::stod(f));
    REQUIRE(chain_times.size() == 5);

    // livox-vertical.toml's gyro scale; the chain finds the rests on the unscaled gyro, dMapper as well
    const Eigen::Vector3d scale(1.0, 1.0, 1.004);
    LinesLogger quiet;
    ImuCalibration calibration;
    calibration.gyro_scale = scale;
    Imu imu = load_imu(raw_file.string(), 0, quiet, calibration);
    const Imu copy = load_imu(copy_file.string(), 0, quiet, calibration);
    REQUIRE(imu.size() == raw_text.size());
    REQUIRE(copy.size() == imu.size());

    const RestsFound r = find_gyro_rests(imu, scale);
    REQUIRE(r.failure.empty());
    REQUIRE(r.start);
    REQUIRE(r.end);
    MESSAGE("dMapper rests: start " << r.start->t0 << "-" << r.start->t1 << " s, end " << r.end->t0 << "-" << r.end->t1 << " s; chain "
                                    << chain_times[0] << "-" << chain_times[1] << ", " << chain_times[2] << "-" << chain_times[3]);
    CHECK(r.start->t0 == chain_times[0]);
    CHECK(r.start->t1 == chain_times[1]);
    CHECK(r.end->t0 == chain_times[2]);
    CHECK(r.end->t1 == chain_times[3]);

    // the chain's means: raw - copy before the start rest's middle (w = 0) and after the end rest's (w = 1)
    const Eigen::Vector3d chain_m0 = raw_text.front() - copy_text.front();
    const Eigen::Vector3d chain_m1 = raw_text.back() - copy_text.back();
    const double d0 = (r.start->mean - chain_m0).cwiseAbs().maxCoeff();
    const double d1 = (r.end->mean - chain_m1).cwiseAbs().maxCoeff();
    MESSAGE(std::setprecision(17) << "start rest mean dMapper " << r.start->mean.transpose() << " chain " << chain_m0.transpose() << " largest difference " << d0);
    MESSAGE(std::setprecision(17) << "end rest mean dMapper " << r.end->mean.transpose() << " chain " << chain_m1.transpose() << " largest difference " << d1);
    CHECK(d0 < 1e-9);
    CHECK(d1 < 1e-9);

    // the corrected samples: the unscaled double before narrowing against the copy's text, and the stored float against
    // the copy as dMapper reads it (with the scale)
    double largest_unscaled = 0.0;
    for (std::size_t j = 0; j < imu.size(); j++)
    {
        Eigen::Vector3d u;
        for (int k = 0; k < 3; k++)
            u[k] = scale[k] == 1.0 ? double(imu[j].gyro[k]) : double(imu[j].gyro[k]) / scale[k];
        u -= rest_gyro_bias_at(r, imu[j].timestamps.first - imu.front().timestamps.first);
        largest_unscaled = std::max(largest_unscaled, (u - copy_text[j]).cwiseAbs().maxCoeff());
    }
    REQUIRE(remove_gyro_bias_from_rests(imu, scale, quiet));
    // dMapper corrects the float it read (the value narrowed once before the bias is taken off, once after), the chain the
    // double of the text: a sample may differ by one float step, never more
    double largest_stored = 0.0;
    float largest_steps = 0.0f;
    std::size_t differing = 0;
    for (std::size_t j = 0; j < imu.size(); j++)
    {
        largest_stored = std::max(largest_stored, double((imu[j].gyro - copy[j].gyro).cwiseAbs().maxCoeff()));
        differing += imu[j].gyro != copy[j].gyro ? 1 : 0;
        for (int k = 0; k < 3; k++)
        {
            const float c = copy[j].gyro[k];
            const float step = std::nextafter(std::abs(c), INFINITY) - std::abs(c);
            largest_steps = std::max(largest_steps, std::abs(imu[j].gyro[k] - c) / step);
        }
    }
    MESSAGE(std::setprecision(6) << imu.size() << " samples; corrected gyro before narrowing vs the copy's text: largest difference "
                                 << largest_unscaled << " rad/s; stored float vs the copy as read: largest " << largest_stored << " rad/s, "
                                 << differing << " samples not bit-equal, largest difference " << largest_steps << " float steps");
    CHECK(largest_steps <= 1.0f);
}
