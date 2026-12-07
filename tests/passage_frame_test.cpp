#include <doctest/doctest.h>

#include "folder_passage_report.h"
#include "folder_result_sink.h"
#include "memory_point_store.h"
#include "odometry_pipeline.h"
#include "passage_stage.h"
#include "serial_executor.h"
#include "synthetic_recording.h"
#include "toml_config_repository.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

// The frame of the passage stage (change passage-fit-stage, group 2): the stage as the pipeline calls it (on the
// made-up walk, whose windows have no readings, it fails safe and leaves the windows), its name and place among the stages, the report port's folder adapter, and the
// results file's passage_fit block. The parts of the stage have their own tests (the back-end's).

namespace fs = std::filesystem;
using namespace synthetic;

namespace
{
    struct RecordingLogger : Logger
    {
        std::vector<std::string> lines;
        void write(LogLevel, std::string_view message) override { lines.emplace_back(message); }
        bool has(const std::string &text) const
        {
            for (const std::string &l : lines)
                if (l.find(text) != std::string::npos)
                    return true;
            return false;
        }
        std::string line_with(const std::string &text) const
        {
            for (const std::string &l : lines)
                if (l.find(text) != std::string::npos)
                    return l;
            return {};
        }
    };

    struct RecordingProgress : ProgressReporter
    {
        std::vector<RunStage> stages;
        int checkpoints = 0;
        void stage_started(RunStage stage) override { stages.push_back(stage); }
        void progress(std::size_t, std::size_t) override {}
        void checkpoint() override { checkpoints++; }
    };

    bool same_poses(const std::vector<Window> &a, const std::vector<Window> &b)
    {
        if (a.size() != b.size())
            return false;
        for (std::size_t w = 0; w < a.size(); w++)
        {
            if (a[w].poses.size() != b[w].poses.size())
                return false;
            for (std::size_t k = 0; k < a[w].poses.size(); k++)
                if (a[w].poses[k].matrix() != b[w].poses[k].matrix())
                    return false;
        }
        return true;
    }

    struct TemporaryFolder
    {
        fs::path path;
        explicit TemporaryFolder(const char *name) : path(fs::temp_directory_path() / name)
        {
            fs::remove_all(path);
            fs::create_directories(path);
        }
        ~TemporaryFolder()
        {
            std::error_code ec;
            fs::remove_all(path, ec);
        }
    };

    std::string read_text(const fs::path &file)
    {
        std::ifstream in(file, std::ios::binary);
        return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
    }
} // namespace

TEST_CASE("passage frame: the stage has its name, between the loop closure and the consistency pass")
{
    CHECK(std::string(run_stage_name(RunStage::PassageFit)) == "Passage fit");
    CHECK(static_cast<int>(RunStage::LoopClosure) < static_cast<int>(RunStage::PassageFit));
    CHECK(static_cast<int>(RunStage::PassageFit) < static_cast<int>(RunStage::Consistency));
}

TEST_CASE("passage frame: on windows without readings the stage fails, says why, and leaves the windows bit for bit")
{
    std::vector<Window> windows = loop_recording(1).windows;
    const std::vector<Window> before = windows;
    OdometryConfig config;
    config.use_passage_fit = true;
    MemoryPointStore points;
    const Imu imu;
    RecordingLogger logger;
    RecordingProgress progress;
    SerialExecutor serial;
    const PassageFitSummary s = run_passage_stage(windows, config, points, imu, serial, logger, progress, nullptr);
    CHECK(s.ran);
    CHECK(s.status == "failed");
    CHECK(!s.error.empty());
    CHECK(s.portions.empty());
    CHECK(same_poses(windows, before));
    CHECK(progress.checkpoints >= 1);
    CHECK(logger.has("passage fit: the stations cannot run: no window has readings"));
    CHECK(logger.has("passage fit summary: failed"));
}

TEST_CASE("passage frame: the pipeline runs the stage only when it is on, reports it as a stage and names it in the stage durations")
{
    const Recording recording = loop_recording(1);
    for (const bool on : {false, true})
    {
        CAPTURE(on);
        OdometryConfig config;
        config.use_passage_fit = on;
        RecordingLogger logger;
        RecordingProgress progress;
        RunInputs inputs;
        inputs.points = std::make_unique<MemoryPointStore>();
        OdometryPipeline pipeline(config, logger, progress, std::move(inputs));
        pipeline.windows = recording.windows;
        pipeline.post_process();

        CHECK(same_poses(pipeline.windows, recording.windows));
        CHECK(pipeline.state.passage_fit.ran == on);
        const bool reported = std::find(progress.stages.begin(), progress.stages.end(), RunStage::PassageFit) != progress.stages.end();
        CHECK(reported == on);
        CHECK(logger.has("passage fit: the stations cannot run") == on);
        if (on)
            CHECK(pipeline.state.passage_fit.status == "failed");
    }
}

TEST_CASE("passage frame: the folder report writes each table as <name>.csv with the stage's columns and values")
{
    TemporaryFolder folder("lidar_odometry_tests_passage_report");
    FolderPassageReport report(folder.path / "out"); // the folder is made when the first table comes
    PassageReportTable t;
    t.name = "passage_portions";
    t.columns = {"portion", "t0", "t1", "to_fit", "reason"};
    t.rows = {{"1", "16.268", "215.388", "1", ""}, {"2", "300.000", "340.500", "0", "one pass"}};
    CHECK(report.table(t));
    CHECK(read_text(folder.path / "out" / "passage_portions.csv") ==
          "portion,t0,t1,to_fit,reason\n1,16.268,215.388,1,\n2,300.000,340.500,0,one pass\n");
    // a table written again replaces the first
    t.rows.pop_back();
    CHECK(report.table(t));
    CHECK(read_text(folder.path / "out" / "passage_portions.csv") == "portion,t0,t1,to_fit,reason\n1,16.268,215.388,1,\n");
    CHECK(report.failed().empty());

    // a folder that cannot be made (a file stands in its place): the table is not kept, and the report says which
    std::ofstream(folder.path / "blocked") << "x";
    FolderPassageReport blocked(folder.path / "blocked");
    CHECK_FALSE(blocked.table(t));
    REQUIRE(blocked.failed().size() == 1);
    CHECK(blocked.failed()[0] == "passage_portions");
}

TEST_CASE("passage frame: the results file carries a passage_fit block only when the stage ran")
{
    const auto results_of = [](const PassageFitSummary &summary)
    {
        TemporaryFolder folder("lidar_odometry_tests_passage_results");
        TomlConfigRepository repository;
        NullLogger logger;
        FolderResultSink sink(folder.path, repository, logger);
        OdometryConfig config;
        OdometryState state;
        state.passage_fit = summary;
        sink.processing_results(config, state, {}, 1.0);
        nlohmann::json j;
        for (const auto &entry : fs::directory_iterator(folder.path))
            if (entry.path().filename().string().rfind("dMapper_results_", 0) == 0)
                j = nlohmann::json::parse(read_text(entry.path()));
        return j;
    };
    const nlohmann::json off = results_of(PassageFitSummary{});
    REQUIRE(off.is_object());
    CHECK_FALSE(off.dump().find("passage_fit") != std::string::npos);

    PassageFitSummary s;
    s.ran = true;
    s.status = "done";
    s.portions.push_back({1, 16.268, 215.388, "published", "witness: supported"});
    s.portions.push_back({2, 300.0, 340.5, "not fitted", "one pass"});
    const std::string text = results_of(s).dump();
    CHECK(text.find("\"passage_fit\"") != std::string::npos);
    CHECK(text.find("\"status\":\"done\"") != std::string::npos);
    CHECK(text.find("\"status\":\"published\"") != std::string::npos);
    CHECK(text.find("\"reason\":\"one pass\"") != std::string::npos);
    CHECK(text.find("\"t_end_s\":215.388") != std::string::npos);
}
