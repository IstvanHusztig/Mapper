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
#include "window_steps.h"

#include <algorithm>
#include <cstdint>
#include <cstring>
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

    std::vector<Window> run(const Recording &r, const OdometryConfig &c, WindowCaptureSink *capture, WindowRecordSink *record,
                            std::vector<WindowVerdict> *verdicts = nullptr)
    {
        Loaded l = load(r);
        NoPreview preview;
        NoProgress progress;
        NullLogger logger;
        double ts_failure = 0.0;
        CHECK(optimize_windows(l.windows, c, l.state, ts_failure, false, l.store, preview, logger, progress, capture, nullptr, nullptr, record));
        if (verdicts)
            *verdicts = l.state.window_verdicts;
        return l.windows;
    }

    // a store that cannot read one window's points
    class UnreadableWindow : public MemoryPointStore
    {
    public:
        explicit UnreadableWindow(std::size_t window) : window_(window) {}
        bool load(PointSet set, std::size_t index, std::vector<Point3Di> &points) override
        {
            return index != window_ && MemoryPointStore::load(set, index, points);
        }

    private:
        std::size_t window_;
    };

    // a window's points can be read once, by its own solve, and not again when the map is rebuilt
    class ReadableOnce : public MemoryPointStore
    {
    public:
        explicit ReadableOnce(std::size_t window) : window_(window) {}
        bool load(PointSet set, std::size_t index, std::vector<Point3Di> &points) override
        {
            return (index != window_ || reads_++ == 0) && MemoryPointStore::load(set, index, points);
        }

    private:
        std::size_t window_;
        int reads_ = 0;
    };

    bool same(const std::vector<Eigen::Affine3d> &a, const std::vector<Eigen::Affine3d> &b)
    {
        if (a.size() != b.size())
            return false;
        for (size_t i = 0; i < a.size(); i++)
            if (a[i].matrix() != b[i].matrix())
                return false;
        return true;
    }

    // what the record keeps of a verdict (schema 3), at exact equality: the flags, the readings they were judged from, and
    // the evidence's fields the row holds (not lm_factor, the normalised moves or the per-term readings)
    void check_same_verdict(const std::optional<WindowVerdict> &a, const std::optional<WindowVerdict> &b)
    {
        REQUIRE(a.has_value() == b.has_value());
        if (!a)
            return;
        CHECK(a->bent == b->bent);
        CHECK(a->bent_severely == b->bent_severely);
        CHECK(a->fast == b->fast);
        CHECK(a->bias_high == b->bias_high);
        const WindowEvidence &x = a->evidence, &y = b->evidence;
        CHECK(x.window == y.window);
        CHECK(x.time_s == y.time_s);
        CHECK(x.heading_bend_deg == y.heading_bend_deg);
        CHECK(x.roll_bend_deg == y.roll_bend_deg);
        CHECK(x.pitch_bend_deg == y.pitch_bend_deg);
        CHECK(x.speed_mps == y.speed_mps);
        CHECK(x.max_bias_deg_s == y.max_bias_deg_s);
        CHECK(x.velocity_chi2 == y.velocity_chi2);
        CHECK(x.information_ratio == y.information_ratio);
        CHECK(x.stop == y.stop);
        CHECK(x.iterations == y.iterations);
        CHECK(x.rejected_steps == y.rejected_steps);
        CHECK(x.steps_not_applied == y.steps_not_applied);
        CHECK(x.big_jump_nodes == y.big_jump_nodes);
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
            CHECK(a.readings->pattern_measured == b.readings->pattern_measured);
            CHECK(a.readings->place_found_again == b.readings->place_found_again);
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
        check_same_verdict(a.verdict, b.verdict);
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

    std::string bytes_of(const fs::path &file)
    {
        std::ifstream in(file, std::ios::binary);
        std::stringstream s;
        s << in.rdbuf();
        return s.str();
    }

    void write_bytes(const fs::path &file, const std::string &bytes)
    {
        std::ofstream out(file, std::ios::binary);
        out.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
    }
}

TEST_CASE("window record: the record leaves the run unchanged, holds every window, and reads back exactly")
{
    const Recording r = loop_recording(1);
    OdometryConfig c = record_config();
    const std::vector<Window> plain = run(r, c, nullptr, nullptr);

    KeepRecord sink;
    c.write_window_record = false; // on by default since 2026-12-14
    const std::vector<Window> off = run(r, c, nullptr, &sink);
    CHECK(sink.writes == 0); // the setting off: nothing kept, even with a sink
    c.write_window_record = true;
    std::vector<WindowVerdict> verdicts;
    const std::vector<Window> recorded = run(r, c, nullptr, &sink, &verdicts);
    REQUIRE(sink.writes == 1);
    // every row holds the verdict the run judged its window by (schema 3)
    REQUIRE(verdicts.size() == sink.kept.rows.size());
    for (size_t i = 0; i < verdicts.size(); i++)
        check_same_verdict(sink.kept.rows[i].verdict, verdicts[i]);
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

    // a window without a verdict is written empty and comes back without one; one with a reading the verdict does not
    // have comes back without that reading
    WindowRecord unjudged = record;
    unjudged.rows[2].verdict.reset();
    REQUIRE(unjudged.rows[4].verdict);
    unjudged.rows[4].verdict->evidence.velocity_chi2.reset();
    const fs::path unjudged_folder = scratch("unjudged");
    REQUIRE(write_window_record(unjudged_folder, unjudged, c, why));
    REQUIRE_MESSAGE(read_window_record(unjudged_folder, back, manifest, why), why);
    CHECK_FALSE(back.rows[2].verdict.has_value());
    check_same_row(back.rows[2], unjudged.rows[2]);
    check_same_row(back.rows[4], unjudged.rows[4]);
    fs::remove_all(unjudged_folder);
    fs::remove_all(folder);
}

// Only window 1 is compared with the full iterations: from window 4 on this recording moves by centimetres to metres with
// any change of the iteration count (59 against 60: 4.7 m at its end), so a difference there says nothing about the rule.
TEST_CASE("window stop rule: the iteration table changes nothing, a limit ends a settled window early, and its record replays")
{
    const Recording r = loop_recording(1);
    OdometryConfig c = record_config();
    const std::vector<Window> plain = run(r, c, nullptr, nullptr);
    const auto logged = [&](WindowRecordSink *record) {
        Loaded l = load(r);
        NoPreview preview;
        NoProgress progress;
        NullLogger logger;
        double ts_failure = 0.0;
        REQUIRE(optimize_windows(l.windows, c, l.state, ts_failure, false, l.store, preview, logger, progress, nullptr, nullptr, nullptr, record));
        return std::make_pair(std::move(l.windows), l.state.window_iterations);
    };
    c.log_iteration_convergence = true;
    const auto [full, full_rows] = logged(nullptr);
    REQUIRE(full_rows.size() == c.nr_iter * plain.size());
    CHECK(full_rows.front().window == 1);
    CHECK(full_rows.back().window == static_cast<int>(plain.size()));
    CHECK(full_rows.front().to_go.m > 0.0);
    CHECK(full_rows.back().to_go.m == 0.0);
    for (size_t i = 0; i < plain.size(); i++)
        CHECK(same(full[i].poses, plain[i].poses));

    c.window_settled_step_m = 1e-5;
    c.write_window_record = true;
    KeepRecord sink;
    const auto [stopped, rows] = logged(&sink);
    CHECK(std::count_if(rows.begin(), rows.end(), [](const WindowIteration &row) { return row.window == 1; }) < c.nr_iter);
    CHECK_FALSE(same(stopped[0].poses, plain[0].poses)); // it stopped before the last iterations
    CHECK(largest_node_step(stopped[0].poses, plain[0].poses).m < 1e-5);

    // the record's counts are forced: every window again bit for bit, with the rule on
    Loaded l = load(r);
    WindowLoop loop;
    NullLogger logger;
    std::string why;
    REQUIRE_MESSAGE(rebuild_window_loop(loop, l.windows, 0, sink.kept, c, l.state, l.store, logger, why), why);
    std::vector<int> forced;
    for (const WindowRecordRow &row : sink.kept.rows)
        forced.push_back(row.last_iteration);
    WindowRange range;
    range.forced_last_iteration = &forced;
    NoPreview preview;
    NoProgress progress;
    double ts_failure = 0.0;
    REQUIRE(process_windows(loop, l.windows, 0, l.windows.size() - 1, c, l.state, ts_failure, false, l.store, preview, logger, progress, range));
    for (size_t i = 0; i < stopped.size(); i++)
        CHECK(same(l.windows[i].poses, stopped[i].poses));
}

TEST_CASE("window record: with the surface pattern on, the rebuild gives the points the run matched against, and its replay repeats the run")
{
    const Recording r = loop_recording(1);
    OdometryConfig c = record_config();
    c.write_window_record = true;
    c.use_surface_pattern = true;
    c.surface_pattern_reference_windows = 3;
    KeepRecord sink;
    const std::vector<Window> full = run(r, c, nullptr, &sink);
    const size_t first = 6;
    REQUIRE(full.size() > first + 2);

    NullLogger logger;
    std::string why;
    Loaded l = load(r);
    WindowLoop loop;
    REQUIRE_MESSAGE(rebuild_window_loop(loop, l.windows, first, sink.kept, c, l.state, l.store, logger, why), why);
    // the points of the three windows before `first`, at their solved poses
    REQUIRE(loop.carry.surface_reference.size() == 3);
    const auto equal = [](const auto &a, const auto &b) { return a.x == b.x && a.y == b.y && a.value == b.value; };
    for (size_t k = 0; k < 3; k++)
    {
        std::vector<Point3Di> points;
        REQUIRE(l.store.load(PointSet::WindowIntermediate, first - 3 + k, points));
        const std::vector<SurfacePoint> expected = surface_points(points, full[first - 3 + k].poses, loop.setup.surface_pattern), &kept = loop.carry.surface_reference[k];
        REQUIRE(!expected.empty());
        CHECK(std::equal(kept.begin(), kept.end(), expected.begin(), expected.end(), equal));
    }
    std::vector<int> forced;
    for (size_t i = first; i < sink.kept.rows.size(); i++)
        forced.push_back(sink.kept.rows[i].last_iteration);
    WindowRange range;
    range.forced_last_iteration = &forced;
    NoPreview preview;
    NoProgress progress;
    double ts_failure = 0.0;
    REQUIRE(process_windows(loop, l.windows, first, l.windows.size() - 1, c, l.state, ts_failure, false, l.store, preview, logger, progress, range));
    for (size_t i = first; i < full.size(); i++)
        CHECK(same(l.windows[i].poses, full[i].poses));
}

// place-after-lost-hold: the solved windows stay where they are, so every step that continues from one has to ask for the move
TEST_CASE("window loop: after a move of the path the next window's guess starts at the moved end")
{
    const Recording r = loop_recording(1);
    const OdometryConfig c = record_config();
    NullLogger logger;
    NoPreview preview;
    NoProgress progress;
    const auto guess_of_window_6 = [&](bool moved)
    {
        Loaded l = load(r);
        WindowLoop loop;
        std::string why;
        double ts_failure = 0.0;
        WindowRecord none;
        none.n_windows = l.windows.size();
        REQUIRE_MESSAGE(rebuild_window_loop(loop, l.windows, 0, none, c, l.state, l.store, logger, why), why);
        REQUIRE(process_windows(loop, l.windows, 0, 5, c, l.state, ts_failure, false, l.store, preview, logger, progress));
        if (moved)
            loop.carry.lost_hold.moves.push_back(PlaceMove{3, 4, 5, Eigen::Vector2d(0.4, -0.3)});
        REQUIRE(process_windows(loop, l.windows, 6, 6, c, l.state, ts_failure, false, l.store, preview, logger, progress));
        return l.windows[6].motion_model_poses;
    };
    const std::vector<Eigen::Affine3d> plain = guess_of_window_6(false), moved = guess_of_window_6(true);
    REQUIRE(plain.size() == moved.size());
    for (size_t k = 0; k < plain.size(); k++)
        CHECK((moved[k].translation() - plain[k].translation() - Eigen::Vector3d(0.4, -0.3, 0.0)).norm() < 1e-9);
}

TEST_CASE("window record: a record of schema 2 (without verdicts) still reads, its windows without a verdict")
{
    const Recording r = loop_recording(1);
    OdometryConfig c = record_config();
    KeepRecord sink;
    run(r, c, nullptr, &sink);
    REQUIRE(sink.writes == 1);
    const fs::path folder = scratch("schema2");
    std::string why;
    REQUIRE(write_window_record(folder, sink.kept, c, why));

    // made into a schema-2 record as an earlier build wrote it: the verdict's columns and the pattern flag (floor_measured) out, schema 2 in the manifest and
    // the node file
    const std::vector<std::string> verdict_columns = {"verdict_bent", "verdict_bent_severely", "verdict_fast", "verdict_bias_high",
                                                      "heading_bend_deg", "roll_bend_deg", "pitch_bend_deg", "speed_mps",
                                                      "max_bias_deg_s", "velocity_chi2", "verdict_information_ratio", "floor_measured", "place_found_again"};
    const auto cells_of = [](const std::string &line)
    {
        std::vector<std::string> cells;
        std::string cell;
        std::istringstream in(line);
        while (std::getline(in, cell, ','))
            cells.push_back(cell);
        if (!line.empty() && line.back() == ',')
            cells.emplace_back();
        return cells;
    };
    {
        std::ifstream in(folder / "window_record.csv", std::ios::binary);
        std::string line;
        std::vector<std::string> lines;
        while (std::getline(in, line))
            lines.push_back(line);
        in.close();
        REQUIRE(!lines.empty());
        const std::vector<std::string> header = cells_of(lines[0]);
        std::vector<bool> keep(header.size(), true);
        std::size_t dropped = 0;
        for (std::size_t k = 0; k < header.size(); k++)
            for (const std::string &v : verdict_columns)
                if (header[k] == v)
                {
                    keep[k] = false;
                    dropped++;
                }
        REQUIRE(dropped == verdict_columns.size());
        std::ofstream out(folder / "window_record.csv", std::ios::binary);
        for (const std::string &l : lines)
        {
            const std::vector<std::string> cells = cells_of(l);
            REQUIRE(cells.size() == header.size());
            bool first = true;
            for (std::size_t k = 0; k < cells.size(); k++)
                if (keep[k])
                {
                    out << (first ? "" : ",") << cells[k];
                    first = false;
                }
            out << "\n";
        }
    }
    {
        std::ifstream in(folder / "run_manifest.json", std::ios::binary);
        std::stringstream text;
        text << in.rdbuf();
        in.close();
        std::string m = text.str();
        const std::string from = "\"schema_version\": 5";
        const std::size_t at = m.find(from);
        REQUIRE(at != std::string::npos);
        m.replace(at, from.size(), "\"schema_version\": 2");
        std::ofstream(folder / "run_manifest.json", std::ios::binary) << m;
    }
    {
        std::fstream nodes(folder / "window_record_nodes.bin", std::ios::binary | std::ios::in | std::ios::out);
        nodes.seekp(8); // after the magic word
        const std::uint32_t two = 2;
        nodes.write(reinterpret_cast<const char *>(&two), sizeof(two));
    }

    WindowRecord back;
    WindowRecordManifest manifest;
    REQUIRE_MESSAGE(read_window_record(folder, back, manifest, why), why);
    CHECK(manifest.schema_version == 2);
    REQUIRE(back.rows.size() == sink.kept.rows.size());
    for (size_t i = 0; i < back.rows.size(); i++)
    {
        CHECK_FALSE(back.rows[i].verdict.has_value());
        CHECK(back.rows[i].poses.size() == sink.kept.rows[i].poses.size());
        CHECK(back.rows[i].last_iteration == sink.kept.rows[i].last_iteration);
    }

    // a schema the build does not read is refused, naming the schemas it reads
    {
        std::ifstream in(folder / "run_manifest.json", std::ios::binary);
        std::stringstream text;
        text << in.rdbuf();
        in.close();
        std::string m = text.str();
        m.replace(m.find("\"schema_version\": 2"), 19, "\"schema_version\": 9");
        std::ofstream(folder / "run_manifest.json", std::ios::binary) << m;
    }
    CHECK_FALSE(read_window_record(folder, back, manifest, why));
    CHECK(why.find("reads 2 to 5") != std::string::npos);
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

    // the rows saved again with CRLF line ends (an editor): still read, header included (master review 2026-12-13)
    {
        std::vector<std::string> crlf = good_rows;
        for (std::string &l : crlf)
            l += "\r";
        write_lines(rows, crlf);
        CHECK_MESSAGE(read_window_record(folder, back, manifest, why), why);
        CHECK(back.rows.size() == sink.kept.rows.size());
        write_lines(rows, good_rows);
    }

    // the node file (binary, format 2): its layout as stated, and every way it can be damaged is refused
    {
        const fs::path nodes = folder / "window_record_nodes.bin";
        const std::string good = bytes_of(nodes);
        const std::size_t head = 8 + 4 + 8, block = 4 + 4, pose = 12 * sizeof(double);
        std::size_t all_nodes = 0;
        for (const WindowRecordRow &row : sink.kept.rows)
            all_nodes += row.poses.size();
        CHECK(good.size() == head + sink.kept.rows.size() * block + all_nodes * pose); // the final pose only, 96 bytes a node
        CHECK(good.substr(0, 8) == "DMWRNODE");

        // a known answer for the layout: x of window 1's first node, set in the file, comes back there
        std::string changed = good;
        const double x = 123.5;
        std::memcpy(&changed[head + block], &x, sizeof(double));
        write_bytes(nodes, changed);
        REQUIRE_MESSAGE(read_window_record(folder, back, manifest, why), why);
        CHECK(back.rows[0].poses[0].translation().x() == 123.5);
        CHECK(back.rows[0].poses[0].translation().y() == sink.kept.rows[0].poses[0].translation().y());
        CHECK(same(back.rows[1].poses, sink.kept.rows[1].poses));

        // cut short, inside the last window and before it
        write_bytes(nodes, good.substr(0, good.size() - 8));
        CHECK_FALSE(read_window_record(folder, back, manifest, why));
        CHECK(why.find("ends inside window") != std::string::npos);
        write_bytes(nodes, good.substr(0, good.size() - sink.kept.rows.back().poses.size() * pose - block));
        CHECK_FALSE(read_window_record(folder, back, manifest, why));
        CHECK(why.find("ends before window") != std::string::npos);

        // more than the manifest's windows
        write_bytes(nodes, good + std::string(8, '\0'));
        CHECK_FALSE(read_window_record(folder, back, manifest, why));
        CHECK(why.find("holds more") != std::string::npos);

        // the second block numbered as the first: doubled
        std::string doubled_block = good;
        const std::uint32_t one = 1;
        std::memcpy(&doubled_block[head + block + sink.kept.rows[0].poses.size() * pose], &one, sizeof(one));
        write_bytes(nodes, doubled_block);
        CHECK_FALSE(read_window_record(folder, back, manifest, why));
        CHECK(why.find("doubled, missing or out of order") != std::string::npos);

        // a node count that is not the row's
        std::string count = good;
        const std::uint32_t fewer = static_cast<std::uint32_t>(sink.kept.rows[0].poses.size() - 1);
        std::memcpy(&count[head + 4], &fewer, sizeof(fewer));
        write_bytes(nodes, count);
        CHECK_FALSE(read_window_record(folder, back, manifest, why));
        CHECK(why.find("its row says") != std::string::npos);

        // not a node file, and none
        // a node file whose schema word is not the manifest's (master review 2026-12-14)
        std::string other_schema = good;
        const std::uint32_t schema_one = 1;
        std::memcpy(&other_schema[8], &schema_one, sizeof(schema_one));
        write_bytes(nodes, other_schema);
        CHECK_FALSE(read_window_record(folder, back, manifest, why));
        CHECK(why.find("the manifest says schema") != std::string::npos);

        write_bytes(nodes, "window,node,x" + good.substr(13));
        CHECK_FALSE(read_window_record(folder, back, manifest, why));
        CHECK(why.find("not a record's node file") != std::string::npos);
        fs::remove(nodes);
        CHECK_FALSE(read_window_record(folder, back, manifest, why));
        write_bytes(nodes, good);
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

    // a record of format 1 (text node file): refused by its manifest, a run makes it again (master review 2026-12-14)
    {
        std::vector<std::string> schema_one = good_manifest;
        bool set = false;
        for (std::string &l : schema_one)
            if (const std::size_t at = l.find("\"schema_version\""); at != std::string::npos)
            {
                l = l.substr(0, l.find(':', at) + 1) + " 1" + (l.find(',', at) != std::string::npos ? "," : "");
                set = true;
            }
        REQUIRE(set);
        write_lines(man, schema_one);
        CHECK_FALSE(read_window_record(folder, back, manifest, why));
        CHECK(why.find("record schema 1") != std::string::npos);
        write_lines(man, good_manifest);
        REQUIRE(read_window_record(folder, back, manifest, why));
    }

    // find_window_record: the folder itself, or the one record_* folder of a result
    fs::path found;
    CHECK(find_window_record(folder, found, why));
    const fs::path result = scratch("result");
    const fs::path a = reserve_record_folder(result), b = reserve_record_folder(result);
    CHECK(a != b); // two runs into one folder get two
    // a reserved folder without its manifest (a run that stopped before it) gives way to a complete record (master
    // review 2026-12-14)
    fs::copy(folder, a);
    CHECK(find_window_record(result, found, why));
    CHECK(found == a);
    fs::copy(folder, b);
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
    // The record holds no motion-model poses: as rebuilt, only the run's first window and the windows before the range
    // differ from the capture (their guess against their poses), nothing else ...
    REQUIRE(captured.first >= 2);
    for (const std::string &d : window_capture_differences(rebuilt, captured))
    {
        bool before_range = d == "first window";
        for (std::size_t w = captured.windows_begin; w < captured.first; w++)
            before_range = before_range || d == "window " + std::to_string(w + 1);
        CHECK_MESSAGE(before_range, "differs in: ", d);
    }
    // ... and in those windows it is that one field: with it taken from the capture, every part is equal
    // the windows before the range, window 1 counted once (master review 2026-12-14)
    CHECK(adopt_unrecorded_model_poses(rebuilt, captured) == (captured.windows_begin > 0 ? 1 : 0) + captured.first - captured.windows_begin);
    for (std::size_t k = 0; captured.windows_begin + k < captured.first; k++)
        CHECK(same(l.windows[captured.windows_begin + k].motion_model_poses, l.windows[captured.windows_begin + k].poses));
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
    std::vector<WindowRecordRow> rows;
    range.record = &rows;
    NoPreview preview;
    NoProgress progress;
    double ts_failure = 0.0;
    REQUIRE(process_windows(loop, l.windows, captured.first, l.windows.size() - 1, c, l.state, ts_failure, false, l.store, preview, logger,
                            progress, range));
    // the record the replay to the end leaves: every window of the run in order, as the run's own (--to-end)
    const WindowRecord continued = continued_record(record, captured.first, std::move(rows));
    CHECK(continued.n_windows == record.n_windows);
    CHECK(continued.end == RecordEnd::complete);
    REQUIRE(continued.rows.size() == record.rows.size());
    for (std::size_t i = 0; i < record.rows.size(); i++)
    {
        const WindowRecordRow &a = continued.rows[i], &b = record.rows[i];
        CHECK(a.window == i);
        CHECK(same(a.poses, b.poses));
        CHECK(a.last_iteration == b.last_iteration);
        CHECK(a.map_rebuilt == b.map_rebuilt);
        CHECK(a.carry.acc_distance == b.carry.acc_distance);
        CHECK(a.carry.map_rebuilds == b.carry.map_rebuilds);
        CHECK(a.consecutive_distance == b.consecutive_distance);
        // a replayed window says that its iterations were forced; everything else of the verdict is the run's
        CHECK(a.stop == (i < captured.first ? b.stop : LmStop::forced));
        REQUIRE(a.verdict);
        std::optional<WindowVerdict> verdict = a.verdict;
        verdict->evidence.stop = b.verdict->evidence.stop;
        check_same_verdict(verdict, b.verdict);
    }
    REQUIRE(outcomes.size() == l.windows.size() - captured.first);
    for (size_t k = 0; k < outcomes.size(); k++)
        CHECK(same(outcomes[k].poses, record.rows[captured.first + k].poses));
    finish_window_loop(loop, l.windows, captured.first, l.state, c, logger, progress);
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
    CHECK(adopt_unrecorded_model_poses(rebuilt, captured) > 0); // the one field the record does not hold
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

TEST_CASE("window record: a replay to the end continues it only where its rows are one run's")
{
    CHECK(why_not_continued(5, true, 3, false).empty());
    CHECK(why_not_continued(5, false, 3, false).find("settings") != std::string::npos);
    CHECK(why_not_continued(5, true, 2, false).find("no verdicts") != std::string::npos);
    CHECK(why_not_continued(5, true, 3, true).find("scaled") != std::string::npos);
    // from the first window on every row is the replay's own
    CHECK(why_not_continued(0, false, 2, false).empty());
    CHECK_FALSE(why_not_continued(0, true, 3, true).empty());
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

TEST_CASE("window loop: a map that cannot be rebuilt stays, the run goes on with a warning and rebuilds it later")
{
    const Recording r = loop_recording(1);
    const OdometryConfig c = record_config();
    const std::size_t none = r.points.size();
    struct Run
    {
        Loaded l;
        WindowRecord record;
    };
    const auto run_with = [&](std::size_t lost)
    {
        Run run{load(r), {}};
        ReadableOnce store(lost);
        for (std::size_t w = 0; w < r.points.size(); w++)
            store.save(PointSet::WindowIntermediate, w, r.points[w]);
        NoPreview preview;
        NoProgress progress;
        NullLogger logger;
        double ts_failure = 0.0;
        KeepRecord record;
        CHECK(optimize_windows(run.l.windows, c, run.l.state, ts_failure, false, store, preview, logger, progress, nullptr, nullptr, nullptr, &record));
        run.record = record.kept;
        return run;
    };
    const auto first_rebuild = [](const WindowRecord &record)
    {
        const auto row = std::find_if(record.rows.begin(), record.rows.end(), [](const WindowRecordRow &w) { return w.map_rebuilt; });
        return static_cast<std::size_t>(row - record.rows.begin());
    };
    const Run usual = run_with(none);
    CHECK(usual.l.state.warnings.empty());
    const std::size_t due = first_rebuild(usual.record);
    REQUIRE(due > 0);
    REQUIRE(due + 1 < none);

    const Run kept = run_with(due - 1);
    CHECK(kept.record.end == RecordEnd::complete);
    REQUIRE(kept.record.rows.size() == none);
    CHECK(kept.record.rows[due].handoff_done);
    CHECK(kept.l.state.warnings.size() == 1); // however often it was tried
    for (std::size_t w = 0; w <= due; w++)
        CHECK(same(kept.l.windows[w].poses, usual.l.windows[w].poses));
    const std::size_t later = first_rebuild(kept.record); // when the window is no longer in the newer half
    CHECK(later > due);
    CHECK(later < none);
}

TEST_CASE("window loop: a window whose points cannot be read stops the run, with the windows after it placed behind the last solved one")
{
    const Recording r = loop_recording(1);
    const OdometryConfig c = record_config();
    for (const std::size_t lost : {std::size_t(0), std::size_t(4)})
    {
        CAPTURE(lost);
        Loaded l = load(r);
        UnreadableWindow store(lost);
        for (std::size_t w = 0; w < r.points.size(); w++)
            store.save(PointSet::WindowIntermediate, w, r.points[w]);
        NoPreview preview;
        NoProgress progress;
        NullLogger logger;
        double ts_failure = 0.0;
        KeepRecord record;
        CHECK_FALSE(optimize_windows(l.windows, c, l.state, ts_failure, false, store, preview, logger, progress, nullptr, nullptr, nullptr, &record));
        CHECK(record.kept.rows.size() == lost);
        CHECK(record.kept.end == RecordEnd::cancelled);
        // every window not solved starts where the one before it ends (place_window_after leaves it there)
        for (std::size_t w = std::max<std::size_t>(lost, 1); w < l.windows.size(); w++)
        {
            Window again = l.windows[w];
            place_window_after(again, l.windows[w - 1].poses.back());
            CHECK((again.poses.front().matrix() - l.windows[w].poses.front().matrix()).cwiseAbs().maxCoeff() < 1e-9);
            CHECK((again.poses.back().matrix() - l.windows[w].poses.back().matrix()).cwiseAbs().maxCoeff() < 1e-9);
        }
    }
}
