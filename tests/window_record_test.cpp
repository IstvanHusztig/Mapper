#include <doctest/doctest.h>

#include "memory_point_store.h"
#include "replay_command.h"
#include "run_odometry.h"
#include "synthetic_loop.h"
#include "synthetic_recording.h"
#include "synthetic_routes.h"
#include "window_capture_file.h"
#include "window_loop.h"
#include "window_record_file.h"
#include "window_replay.h"

#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

// The record of a run as the light checkpoint (per-term-probes D14, D32; tasks 19.1-19.3), on one lap of the loop
// recording (synthetic_recording.h): the record leaves the run unchanged and reads back exactly; the loop's state rebuilt
// from it equals the run's own capture bit for bit; a replay from it repeats the run's windows bit for bit.

using namespace synthetic;
namespace fs = std::filesystem;

namespace
{
    class NoPreview : public PreviewSink
    {
    public:
        void calibration_validation(const std::vector<Point3Di> &, std::size_t, Logger &) override {}
        void window_cloud(std::size_t, const std::vector<Eigen::Vector3d> &, const std::vector<unsigned short> &,
                          const std::vector<double> &) override {}
        std::string location() const override { return "none"; }
    };

    class NoProgress : public ProgressReporter
    {
    public:
        void stage_started(RunStage) override {}
        void progress(std::size_t, std::size_t) override {}
        void checkpoint() override {}
    };

    class KeepCapture : public WindowCaptureSink
    {
    public:
        bool write(const WindowCapture &capture, std::string &) override
        {
            kept = capture;
            return true;
        }
        WindowCapture kept;
    };

    class KeepRecord : public WindowRecordSink
    {
    public:
        bool write(const WindowRecord &record, std::string &) override
        {
            kept = record;
            writes++;
            return true;
        }
        WindowRecord kept;
        int writes = 0;
    };

    OdometryConfig record_config()
    {
        OdometryConfig c;
        c.nr_iter = 5;
        c.real_time_threshold_seconds = 1000.0; // the time limit must not end a window here
        c.in_out_params_indoor.resolution_X = c.in_out_params_indoor.resolution_Y = c.in_out_params_indoor.resolution_Z = 0.3;
        c.sliding_window_trajectory_length_threshold = 6.0; // the map is rebuilt inside the lap, so the rebuild meets one
        return c;
    }

    // what OdometryPipeline::load leaves for the loop: the windows, the store with their points, the state with the
    // initial points (the map is seeded from window 0's points at their true poses)
    struct Loaded
    {
        std::vector<Window> windows;
        MemoryPointStore store;
        OdometryState state;
    };

    Loaded load(const Recording &r)
    {
        Loaded l;
        for (size_t w = 0; w < r.points.size(); w++)
            l.store.save(PointSet::WindowIntermediate, w, r.points[w]);
        l.state.m_g = r.truth[0][0];
        for (const Point3Di &p : r.points[0])
        {
            Point3Di q = p;
            q.point = r.truth[0][0].inverse() * (r.truth[0][p.index_pose] * p.point);
            l.state.initial_points.push_back(q);
        }
        l.windows = r.windows;
        return l;
    }

    std::vector<Window> run(const Recording &r, const OdometryConfig &c, WindowCaptureSink *capture, WindowRecordSink *record)
    {
        Loaded l = load(r);
        NoPreview preview;
        NoProgress progress;
        NullLogger logger;
        double ts_failure = 0.0;
        CHECK(optimize_windows(l.windows, c, l.state, ts_failure, false, l.store, preview, logger, progress, capture, nullptr, nullptr, record));
        return l.windows;
    }

    bool same(const std::vector<Eigen::Affine3d> &a, const std::vector<Eigen::Affine3d> &b)
    {
        if (a.size() != b.size())
            return false;
        for (size_t i = 0; i < a.size(); i++)
            if (a[i].matrix() != b[i].matrix())
                return false;
        return true;
    }

    // every value of two rows, at exact equality
    void check_same_row(const WindowRecordRow &a, const WindowRecordRow &b)
    {
        CHECK(a.window == b.window);
        CHECK(a.first_time_s == b.first_time_s);
        CHECK(a.last_time_s == b.last_time_s);
        CHECK(a.nodes == b.nodes);
        CHECK(a.last_iteration == b.last_iteration);
        CHECK(a.stop == b.stop);
        CHECK(a.rejected_steps == b.rejected_steps);
        CHECK(a.steps_not_applied == b.steps_not_applied);
        CHECK(a.big_jump_nodes == b.big_jump_nodes);
        CHECK(a.handoff_done == b.handoff_done);
        CHECK(a.map_rebuilt == b.map_rebuilt);
        CHECK(same(a.poses, b.poses));
        CHECK(same(a.motion_model_poses, b.motion_model_poses));
        CHECK(a.gyro_bias.mean == b.gyro_bias.mean);
        CHECK(a.gyro_bias.covariance == b.gyro_bias.covariance);
        CHECK(a.velocity.start == b.velocity.start);
        CHECK(a.velocity.end == b.velocity.end);
        CHECK(a.velocity.end_covariance == b.velocity.end_covariance);
        REQUIRE(a.readings.has_value() == b.readings.has_value());
        if (a.readings)
        {
            CHECK(a.readings->information_ratio == b.readings->information_ratio);
            CHECK(a.readings->weak_axis == b.readings->weak_axis);
            CHECK(a.readings->at_rest == b.readings->at_rest);
            CHECK(a.readings->placed_move == b.readings->placed_move);
            CHECK(a.readings->duration_s == b.readings->duration_s);
        }
        const RecordedCarry &x = a.carry, &y = b.carry;
        CHECK(x.bias.mean == y.bias.mean);
        CHECK(x.bias.covariance == y.bias.covariance);
        CHECK(x.acc_gravity == y.acc_gravity);
        CHECK(x.acc_offset_cov == y.acc_offset_cov);
        CHECK(x.acc_distance == y.acc_distance);
        CHECK(x.stationary_windows == y.stationary_windows);
        CHECK(x.map_rebuilds == y.map_rebuilds);
        CHECK(x.acc_term_windows == y.acc_term_windows);
        CHECK(x.rest_windows == y.rest_windows);
        CHECK(x.velocity_valid == y.velocity_valid);
        CHECK(x.velocity_mean == y.velocity_mean);
        CHECK(x.velocity_cov == y.velocity_cov);
        CHECK(x.velocity_time_s == y.velocity_time_s);
        CHECK(x.first_window_at_rest == y.first_window_at_rest);
        CHECK(a.consecutive_distance == b.consecutive_distance);
    }

    fs::path scratch(const std::string &name)
    {
        const fs::path p = fs::temp_directory_path() / ("dmapper_window_record_test_" + name);
        fs::remove_all(p);
        return p;
    }

    std::vector<std::string> lines_of(const fs::path &file)
    {
        std::ifstream in(file, std::ios::binary);
        std::vector<std::string> lines;
        std::string line;
        while (std::getline(in, line))
            lines.push_back(line);
        return lines;
    }

    void write_lines(const fs::path &file, const std::vector<std::string> &lines)
    {
        std::ofstream out(file, std::ios::binary);
        for (const std::string &l : lines)
            out << l << "\n";
    }
}

TEST_CASE("window record: the record leaves the run unchanged, holds every window, and reads back exactly")
{
    const Recording r = loop_recording(1);
    OdometryConfig c = record_config();
    const std::vector<Window> plain = run(r, c, nullptr, nullptr);

    KeepRecord sink;
    const std::vector<Window> off = run(r, c, nullptr, &sink);
    CHECK(sink.writes == 0); // the setting off: nothing kept, even with a sink
    c.write_window_record = true;
    const std::vector<Window> recorded = run(r, c, nullptr, &sink);
    REQUIRE(sink.writes == 1);
    const WindowRecord &record = sink.kept;
    for (size_t i = 0; i < plain.size(); i++)
    {
        CHECK(same(plain[i].poses, off[i].poses));
        CHECK(same(plain[i].poses, recorded[i].poses));
    }
    CHECK(record.end == RecordEnd::complete);
    CHECK(record.n_windows == plain.size());
    REQUIRE(record.rows.size() == plain.size());
    int rebuilt = 0;
    for (size_t i = 0; i < plain.size(); i++)
    {
        CHECK(record.rows[i].window == i);
        CHECK(record.rows[i].handoff_done);
        // the row holds the window as the loop left it (finish_run then sets the motion model to the result)
        CHECK(same(record.rows[i].poses, plain[i].poses));
        rebuilt += record.rows[i].map_rebuilt;
    }
    MESSAGE(record.rows.size(), " windows recorded, map rebuilt in ", rebuilt);
    CHECK(rebuilt > 0);

    // written and read back: every value equal
    const fs::path folder = scratch("roundtrip");
    std::string why;
    REQUIRE(write_window_record(folder, record, c, why));
    WindowRecord back;
    WindowRecordManifest manifest;
    REQUIRE_MESSAGE(read_window_record(folder, back, manifest, why), why);
    CHECK(manifest.schema_version == kWindowRecordSchemaVersion);
    CHECK(manifest.stage == "odometry");
    CHECK(back.n_windows == record.n_windows);
    CHECK(back.end == record.end);
    REQUIRE(back.rows.size() == record.rows.size());
    bool some_without_readings = false;
    for (size_t i = 0; i < record.rows.size(); i++)
    {
        check_same_row(back.rows[i], record.rows[i]);
        some_without_readings = some_without_readings || !record.rows[i].readings;
    }

    // a window without readings is written empty, not 0, and comes back without them
    WindowRecord with_gap = record;
    with_gap.rows[3].readings.reset();
    const fs::path gap = scratch("gap");
    REQUIRE(write_window_record(gap, with_gap, c, why));
    REQUIRE(read_window_record(gap, back, manifest, why));
    CHECK_FALSE(back.rows[3].readings.has_value());
    check_same_row(back.rows[3], with_gap.rows[3]);
    fs::remove_all(gap);
    fs::remove_all(folder);
}

TEST_CASE("window record: a partial record, a doubled or missing window and a wrong count are refused")
{
    const Recording r = loop_recording(1);
    OdometryConfig c = record_config();
    c.write_window_record = true;
    KeepRecord sink;
    run(r, c, nullptr, &sink);
    const fs::path folder = scratch("refused");
    std::string why;
    REQUIRE(write_window_record(folder, sink.kept, c, why));
    WindowRecord back;
    WindowRecordManifest manifest;
    const fs::path rows = folder / "window_record.csv", man = folder / "run_manifest.json";
    const std::vector<std::string> good_rows = lines_of(rows), good_manifest = lines_of(man);

    // without the manifest: a partial record
    fs::rename(man, folder / "kept.json");
    CHECK_FALSE(read_window_record(folder, back, manifest, why));
    CHECK(why.find("partial record") != std::string::npos);
    fs::rename(folder / "kept.json", man);
    REQUIRE(read_window_record(folder, back, manifest, why));

    // saved again with CRLF line ends (an editor): still read, header included (master review 2026-12-13)
    {
        const fs::path nodes = folder / "window_record_nodes.csv";
        const std::vector<std::string> good_nodes = lines_of(nodes);
        for (const fs::path &f : {rows, nodes})
        {
            std::vector<std::string> crlf = lines_of(f);
            for (std::string &l : crlf)
                l += "\r";
            write_lines(f, crlf);
        }
        CHECK_MESSAGE(read_window_record(folder, back, manifest, why), why);
        CHECK(back.rows.size() == sink.kept.rows.size());
        write_lines(rows, good_rows);
        write_lines(nodes, good_nodes);
    }

    // the node file's two pose blocks named in swapped order: refused, not read with the poses swapped
    {
        const fs::path nodes = folder / "window_record_nodes.csv";
        const std::vector<std::string> good_nodes = lines_of(nodes);
        std::vector<std::string> swapped = good_nodes;
        std::string &h = swapped[0];
        const std::size_t model = h.find(",model_x");
        REQUIRE(model != std::string::npos);
        const std::size_t poses = std::string("window,node").size();
        h = "window,node" + h.substr(model) + h.substr(poses, model - poses);
        write_lines(nodes, swapped);
        CHECK_FALSE(read_window_record(folder, back, manifest, why));
        CHECK(why.find("the header is") != std::string::npos);
        write_lines(nodes, good_nodes);
        REQUIRE(read_window_record(folder, back, manifest, why));
    }

    // the right count, but window 3 doubled in place of window 4
    std::vector<std::string> doubled = good_rows;
    doubled[4] = doubled[3];
    write_lines(rows, doubled);
    CHECK_FALSE(read_window_record(folder, back, manifest, why));
    CHECK(why.find("doubled, missing or out of order") != std::string::npos);

    // a row missing: the manifest's count does not match
    std::vector<std::string> missing = good_rows;
    missing.pop_back();
    write_lines(rows, missing);
    CHECK_FALSE(read_window_record(folder, back, manifest, why));

    // a value that is not a number
    std::vector<std::string> bad = good_rows;
    bad[2].replace(bad[2].find(','), 1, ",x");
    write_lines(rows, bad);
    CHECK_FALSE(read_window_record(folder, back, manifest, why));
    write_lines(rows, good_rows);
    REQUIRE(read_window_record(folder, back, manifest, why));

    // find_window_record: the folder itself, or the one record_* folder of a result
    fs::path found;
    CHECK(find_window_record(folder, found, why));
    const fs::path result = scratch("result");
    const fs::path a = reserve_record_folder(result), b = reserve_record_folder(result);
    CHECK(a != b); // two runs into one folder get two
    CHECK_FALSE(find_window_record(result, found, why));
    CHECK(why.find("more than one") != std::string::npos);
    fs::remove_all(b);
    CHECK(find_window_record(result, found, why));
    CHECK(found == a);
    fs::remove_all(result);
    fs::remove_all(folder);
}

TEST_CASE("window record: the loop's state rebuilt from the record equals the run's own capture, and a replay from it repeats "
          "the run bit for bit")
{
    const Recording r = loop_recording(1);
    OdometryConfig c = record_config();
    c.write_window_record = true;
    c.capture_windows_from_s = 5.0;
    c.capture_windows_to_s = 12.0;
    KeepCapture capture;
    KeepRecord sink;
    const std::vector<Window> ran = run(r, c, &capture, &sink);
    const WindowCapture &captured = capture.kept;
    REQUIRE(captured.last > captured.first);
    const WindowRecord &record = sink.kept;

    // the known answer of task 19.2: windows, points, maps, carry and outcomes, part by part
    Loaded l = load(r);
    WindowLoop loop;
    NullLogger logger;
    std::string why;
    REQUIRE_MESSAGE(rebuild_window_loop(loop, l.windows, captured.first, record, c, l.state, l.store, logger, why), why);
    WindowCapture rebuilt = capture_of_loop(l.windows, captured.first, captured.last, loop, l.state, l.store);
    for (size_t i = captured.first; i <= captured.last; i++)
        rebuilt.outcomes.push_back(WindowOutcome{record.rows[i].last_iteration, record.rows[i].poses, record.rows[i].rejected_steps,
                                                 record.rows[i].steps_not_applied});
    const std::vector<std::string> differ = window_capture_differences(rebuilt, captured);
    std::string list;
    for (const std::string &d : differ)
        list += d + "; ";
    CHECK_MESSAGE(differ.empty(), "differs in: ", list);

    // the replay from the rebuilt state, iterations forced from the record, to the run's last window: bit for bit
    std::vector<int> forced;
    for (size_t i = captured.first; i < record.rows.size(); i++)
        forced.push_back(record.rows[i].last_iteration);
    WindowRange range;
    std::vector<WindowOutcome> outcomes;
    range.outcomes = &outcomes;
    range.forced_last_iteration = &forced;
    NoPreview preview;
    NoProgress progress;
    double ts_failure = 0.0;
    REQUIRE(process_windows(loop, l.windows, captured.first, l.windows.size() - 1, c, l.state, ts_failure, false, l.store, preview, logger,
                            progress, range));
    REQUIRE(outcomes.size() == l.windows.size() - captured.first);
    for (size_t k = 0; k < outcomes.size(); k++)
        CHECK(same(outcomes[k].poses, record.rows[captured.first + k].poses));
    finish_window_loop(loop, l.windows, captured.first, l.state, c, logger);
    for (size_t i = 0; i < ran.size(); i++)
        CHECK(same(l.windows[i].poses, ran[i].poses));

    // from window 0: nothing to rebuild, the run's start
    Loaded l0 = load(r);
    WindowLoop loop0;
    REQUIRE(rebuild_window_loop(loop0, l0.windows, 0, record, c, l0.state, l0.store, logger, why));
}

#ifdef NDEBUG
constexpr bool inertial_record_case_skipped = false;
#else
constexpr bool inertial_record_case_skipped = true; // the real front end and 14 windows with the accelerometer term
#endif

// The loop recording above has no accelerometer samples, so its carry keeps the inertial defaults. Route R3 (rest, walk,
// rest) through the real front end with imu_always_on: the velocity, gravity, offset and rest carry hold values of
// their own, and the rebuild must still equal the run's capture (master review 2026-12-13).
TEST_CASE("window record: with the accelerometer term in every window, the rebuilt state equals the run's capture" *
          doctest::skip(inertial_record_case_skipped))
{
    const SensorProfile sensor = loop_sensor(3);
    static const InertialRecording rec = generate_loop_recording(loop_route(3), sensor, loop_candidate_config(sensor), LoopWorld::matched);
    OdometryConfig c = loop_candidate_config(rec.sensor);
    c.imu_always_on = true;
    c.real_time_threshold_seconds = 1000.0; // the time limit must not end a window here
    constexpr std::size_t n_windows = 14;
    const auto cut_of = [&](Cut &cut)
    {
        cut_into_windows(cut, rec, c);
        REQUIRE(cut.ok);
        REQUIRE(cut.windows.size() >= n_windows);
        cut.windows.resize(n_windows);
    };

    Cut run_cut;
    cut_of(run_cut);
    c.write_window_record = true;
    c.capture_windows_from_s = run_cut.windows[8].timestamps[0].first - run_cut.windows[0].timestamps[0].first - 0.01;
    c.capture_windows_to_s = c.capture_windows_from_s + 0.02;
    KeepCapture capture;
    KeepRecord sink;
    NoPreview preview;
    NoProgress progress;
    NullLogger logger;
    double ts_failure = 0.0;
    REQUIRE(optimize_windows(run_cut.windows, c, run_cut.state, ts_failure, false, run_cut.store, preview, logger, progress, &capture,
                             nullptr, nullptr, &sink));
    const WindowCapture &captured = capture.kept;
    const WindowRecord &record = sink.kept;
    REQUIRE(captured.first >= 2);
    REQUIRE(record.rows.size() == n_windows);

    // the carry restored at the capture's start is not the default one
    const RecordedCarry &carry = record.rows[captured.first - 1].carry;
    CHECK(carry.velocity_valid);
    CHECK(carry.acc_term_windows > 0);
    CHECK(carry.acc_gravity.norm() > 0.0);
    CHECK(carry.velocity_cov != Eigen::Matrix3d::Identity());

    Cut cut;
    cut_of(cut);
    WindowLoop loop;
    std::string why;
    REQUIRE_MESSAGE(rebuild_window_loop(loop, cut.windows, captured.first, record, c, cut.state, cut.store, logger, why), why);
    WindowCapture rebuilt = capture_of_loop(cut.windows, captured.first, captured.last, loop, cut.state, cut.store);
    for (size_t i = captured.first; i <= captured.last; i++)
        rebuilt.outcomes.push_back(WindowOutcome{record.rows[i].last_iteration, record.rows[i].poses, record.rows[i].rejected_steps,
                                                 record.rows[i].steps_not_applied});
    const std::vector<std::string> differ = window_capture_differences(rebuilt, captured);
    std::string list;
    for (const std::string &d : differ)
        list += d + "; ";
    CHECK_MESSAGE(differ.empty(), list);
}

TEST_CASE("window record: a record that does not fit is refused by the rebuild, and a changed pose is caught")
{
    const Recording r = loop_recording(1);
    OdometryConfig c = record_config();
    c.write_window_record = true;
    KeepRecord sink;
    run(r, c, nullptr, &sink);
    NullLogger logger;
    std::string why;

    // a record that ends before the window asked for
    WindowRecord shorter = sink.kept;
    shorter.rows.resize(4);
    shorter.end = RecordEnd::cancelled;
    {
        Loaded l = load(r);
        WindowLoop loop;
        CHECK_FALSE(rebuild_window_loop(loop, l.windows, 6, shorter, c, l.state, l.store, logger, why));
        CHECK(why.find("does not reach window 7") != std::string::npos);
    }
    // another recording's windows: the timestamps do not fit
    WindowRecord shifted = sink.kept;
    shifted.rows[2].first_time_s += 1e-6;
    {
        Loaded l = load(r);
        WindowLoop loop;
        CHECK_FALSE(rebuild_window_loop(loop, l.windows, 6, shifted, c, l.state, l.store, logger, why));
        CHECK(why.find("window 3 of the record does not fit") != std::string::npos);
    }
    // a first pose moved by a micrometre: the distances rebuilt are not the record's, so the map would not be the run's
    // (the rebuild's own check reads the distances only; the known answer above is the full one)
    WindowRecord moved = sink.kept;
    moved.rows[2].poses.front().translation().x() += 1e-6;
    {
        Loaded l = load(r);
        WindowLoop loop;
        CHECK_FALSE(rebuild_window_loop(loop, l.windows, 6, moved, c, l.state, l.store, logger, why));
        CHECK(why.find("differs from the record") != std::string::npos);
    }
}

TEST_CASE("replay from the record: the command line")
{
    ReplayCommand c;
    std::string why;
    const auto parse = [&](std::vector<std::string> args) { return parse_replay_from_command(args, c, why); };
    CHECK(parse({"res", "rec", "p.toml", "--windows", "10-20"}) == 0);
    CHECK(c.record == "res");
    CHECK(c.recording == "rec");
    CHECK(c.params == "p.toml");
    CHECK(c.first == 9);
    CHECK(c.last == 19);
    CHECK_FALSE(c.clock_free);
    CHECK(parse({"res", "rec", "p.toml", "--windows", "10-end", "--term-scale", "velocity_prior=0.5"}) == 0);
    CHECK(c.last == std::numeric_limits<std::size_t>::max());
    CHECK(c.clock_free); // a change implies clock-free
    CHECK(parse({"res", "rec", "p.toml", "--windows", "10-end", "--to-end", "--out", "o"}) == 0);
    CHECK(c.to_end);
    CHECK(parse({"res", "rec", "p.toml", "--against", "cap.bin"}) == 0);
    CHECK(c.against == "cap.bin");

    CHECK(parse({"res", "rec", "p.toml"}) == 2);                                             // neither --windows nor --against
    CHECK(parse({"res", "rec", "p.toml", "--windows", "1-2", "--against", "c"}) == 2);       // both
    CHECK(parse({"res", "rec", "p.toml", "--windows", "5-3"}) == 2);                         // b < a
    CHECK(parse({"res", "rec", "p.toml", "--windows", "0-3"}) == 2);                         // from 1
    CHECK(parse({"res", "rec", "p.toml", "--windows", "3"}) == 2);                           // not a range
    CHECK(parse({"res", "rec", "p.toml", "--windows", "3-9", "--to-end", "--out", "o"}) == 2); // --to-end needs a-end
    CHECK(parse({"res", "rec", "p.toml", "--windows", "3-end", "--to-end"}) == 2);           // --to-end needs --out
    CHECK(parse({"res", "rec", "p.toml", "--against", "c", "--clock-free"}) == 2);           // --against compares only
    CHECK(parse({"res", "p.toml", "--windows", "1-2"}) == 2);                                // two positionals
    CHECK(parse({"res", "rec", "p.toml", "--windows", "1-2", "--frobnicate"}) == 2);         // unknown option
    // --replay does not take the record's options
    CHECK(parse_replay_command({"cap", "p.toml", "--windows", "1-2"}, c, why) == 2);
}
