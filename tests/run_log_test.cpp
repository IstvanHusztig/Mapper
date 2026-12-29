// per-term-probes 11.2, 11.4, 11.10: what a run leaves in its result folder for whoever is sent it: the log, the
// recording's hashes, and a report that needs nothing but the folder.

#include <doctest/doctest.h>

#include "gui_view_model.h"
#include "report_command.h"
#include "recording_files.h"
#include "recording_hashes.h"
#include "result_places.h"
#include "run_folder.h"
#include "run_log_file.h"
#include "run_result_folder.h"
#include "sha256.h"
#include "still_recording.h"
#include "window_record_file.h"

#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <regex>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#ifdef _WIN32
#include <windows.h>
#endif

namespace fs = std::filesystem;

namespace
{
    // a folder of its own, removed again at the end of the test
    struct Folder
    {
        fs::path path;
        explicit Folder(const std::string &name) : path(fs::temp_directory_path() / ("dmapper_run_log_" + name))
        {
            fs::remove_all(path);
            fs::create_directories(path);
        }
        ~Folder()
        {
            std::error_code error;
            fs::remove_all(path, error);
        }
    };

    std::string text_of(const fs::path &file)
    {
        std::ifstream in(file, std::ios::binary);
        return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
    }

    std::vector<fs::path> logs_in(const fs::path &folder)
    {
        std::vector<fs::path> out;
        for (const auto &e : fs::directory_iterator(folder))
            if (e.path().filename().string().starts_with(run_log_prefix))
                out.push_back(e.path());
        return out;
    }

    std::vector<std::string> names_in(const fs::path &folder)
    {
        std::vector<std::string> out;
        for (const auto &e : fs::directory_iterator(folder))
            out.push_back(e.path().filename().string());
        std::sort(out.begin(), out.end());
        return out;
    }

    // the messages without their times, every number a #
    std::multiset<std::string> messages_of(const fs::path &log)
    {
        std::multiset<std::string> out;
        std::istringstream in(text_of(log));
        for (std::string line; std::getline(in, line);)
        {
            std::string message;
            for (const char c : line.substr(9))
                if (c < '0' || c > '9')
                    message += c;
                else if (message.empty() || message.back() != '#')
                    message += '#';
            out.insert(message);
        }
        return out;
    }

    std::string replaced(std::string text, const std::string &what, const std::string &by)
    {
        for (std::size_t at = 0; (at = text.find(what, at)) != std::string::npos; at += by.size())
            text.replace(at, what.size(), by);
        return text;
    }

    // every file and folder of a result folder but the run's log, by its path without the date and time. Taken out of the
    // texts: the folder's own path and name, dates with times, and how long the run took; everything else counts.
    std::map<std::string, std::string> files_of_result(const fs::path &folder)
    {
        const std::regex date_time("[0-9]{4}-[0-9]{2}-[0-9]{2}[_T ][0-9]{2}[-:][0-9]{2}([-:][0-9]{2})?");
        const std::regex elapsed("(\"elapsed[_ ]time[_ ]seconds\" *: *)[0-9.e+-]+");
        const std::string in_json = replaced(folder.string(), "\\", "\\\\");
        std::map<std::string, std::string> out;
        for (const auto &e : fs::recursive_directory_iterator(folder))
        {
            const std::string name = fs::relative(e.path(), folder).generic_string();
            if (name.starts_with(run_log_prefix))
                continue;
            if (e.is_directory())
            {
                out[std::regex_replace(name, date_time, "<time>") + "/"] = "";
                continue;
            }
            std::string text = text_of(e.path());
            const std::string kind = e.path().extension().string();
            if (kind == ".json" || kind == ".csv" || kind == ".toml" || kind == ".mjs")
            {
                text = std::regex_replace(text, date_time, "<time>");
                text = replaced(replaced(text, in_json, "<folder>"), folder.filename().string(), "<run>");
                text = std::regex_replace(text, elapsed, "$1<s>");
            }
            CHECK(out.emplace(std::regex_replace(name, date_time, "<time>"), text).second); // one file of each kind
        }
        return out;
    }

    // the report's part 6 names this
    bool says(const RunResult &r, const std::string &words)
    {
        return std::any_of(r.not_recorded.begin(), r.not_recorded.end(), [&](const std::string &n) { return n.find(words) != std::string::npos; });
    }

    std::vector<RecordedFile> hashes_of(const fs::path &laz, const fs::path &csv)
    {
        RecordingFiles files;
        files.laz = {laz.string()};
        files.csv = {csv.string()};
        return RecordingHashes(files).wait();
    }
}

TEST_CASE("sha256: the standard's own examples, whole and in pieces")
{
    const auto hash = [](const std::string &text) {
        Sha256 h;
        h.add(text.data(), text.size());
        return h.hex();
    };
    CHECK(hash("") == "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
    CHECK(hash("abc") == "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
    CHECK(hash("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq") == "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
    const std::string million(1000000, 'a');
    CHECK(hash(million) == "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0");
    Sha256 pieces;
    for (std::size_t at = 0, n = 1; at < million.size(); at += n, n = n % 197 + 1)
        pieces.add(million.data() + at, (std::min)(n, million.size() - at));
    CHECK(pieces.hex() == hash(million));
    CHECK_FALSE(sha256_of_file(fs::temp_directory_path() / "dmapper_no_such_file").has_value());
}

TEST_CASE("recording hashes: a copy elsewhere is the same recording; a changed value, a missing file and another order are told apart")
{
    const Folder here("hash_here"), there("hash_there");
    std::ofstream(here.path / "lidar0000.laz", std::ios::binary) << "points";
    std::ofstream(here.path / "imu0000.csv", std::ios::binary) << "1 0.25 0.50\n";
    fs::copy_file(here.path / "lidar0000.laz", there.path / "renamed.laz");
    fs::copy_file(here.path / "imu0000.csv", there.path / "renamed.csv");
    const auto original = hashes_of(here.path / "lidar0000.laz", here.path / "imu0000.csv");
    REQUIRE(original.size() == 2);
    CHECK(original[0].role == "lidar");
    CHECK(original[0].name == "lidar0000.laz");
    CHECK(original[1].bytes == 12);
    CHECK(recording_differences(original, hashes_of(there.path / "renamed.laz", there.path / "renamed.csv")).empty());

    std::ofstream(there.path / "renamed.csv", std::ios::binary | std::ios::trunc) << "1 0.25 0.51\n"; // as long as before
    CHECK(recording_differences(original, hashes_of(there.path / "renamed.laz", there.path / "renamed.csv")) == "renamed.csv is not the run's imu0000.csv");
    CHECK(recording_differences(original, {original[0]}) == "1 files where the run read 2");
    CHECK(recording_differences(original, {original[1], original[0]}) == "the same files in another order");
    CHECK(hashes_of(here.path / "lidar0000.laz", here.path / "gone.csv").empty()); // unread is not hashed as empty
}

TEST_CASE("run log: paths are written from the named folders on, in every spelling")
{
#ifdef _WIN32
    const PathShortener paths({"C:\\Users\\Some One\\scans\\walk", "D:\\work\\walk\\lio_result_3", "C:\\Users\\Some One\\my settings.toml"});
    CHECK(paths.shortened("read C:\\Users\\Some One\\scans\\walk\\imu.csv") == "read walk\\imu.csv");
    CHECK(paths.shortened("read c:/users/some one/scans/walk/imu.csv") == "read walk/imu.csv");
    CHECK(paths.shortened("saving to \"D:\\\\work\\\\walk\\\\lio_result_3\\\\session.mjs\"") == "saving to \"lio_result_3\\\\session.mjs\"");
    CHECK(paths.shortened("read C:\\Users\\Some One/scans\\walk/imu.csv") == "read walk/imu.csv"); // both separators in one path
    CHECK(paths.shortened("C:\\Users\\Some One\\scans\\a, C:\\Users\\Some One\\scans\\b") == "a, b");
    CHECK(paths.shortened("settings: C:\\Users\\Some One\\my settings.toml") == "settings: my settings.toml");
    CHECK(paths.shortened("twice D:\\work\\a D:\\work\\b") == "twice D:\\work\\a D:\\work\\b"); // only what is above a named folder
#endif
    CHECK(PathShortener({}).shortened("no path / here") == "no path / here");
}

TEST_CASE("run folder: running, saved, failed and stopped; the numbers of all are taken, and nothing else is deleted")
{
    const Folder rec("folder");
    fs::create_directories(rec.path / "lio_result_0");
    std::ofstream(rec.path / "lio_result_0" / "mine.txt") << "kept";
    RunLogFile log;
    RunFolder run(log);

    REQUIRE(run.start(rec.path, ""));
    log.write(LogLevel::Warning, "first\nsecond");
    CHECK(names_in(rec.path) == std::vector<std::string>{"lio_result_0", "lio_result_1_running"});
    CHECK(text_of(logs_in(rec.path / "lio_result_1_running").at(0)).find(" WARNING second\n") != std::string::npos); // there at once
    CHECK(run.begin_result() == rec.path / "lio_result_1");
    log.write(LogLevel::Info, "third");
    run.finished();
    log.write(LogLevel::Info, "after the run");
    CHECK(names_in(rec.path) == std::vector<std::string>{"lio_result_0", "lio_result_1"});
    const std::string text = text_of(logs_in(rec.path / "lio_result_1").at(0));
    CHECK(text.find("first") < text.find("third"));
    CHECK(text.find("settings: built-in") != std::string::npos);
    CHECK(text.find("after the run") == std::string::npos);

    REQUIRE(run.start(rec.path, "")); // an error before anything was saved, and one while saving
    CHECK(run.failed() == rec.path / "lio_result_2_failed");
    REQUIRE(run.start(rec.path, ""));
    std::ofstream(run.begin_result() / "part.txt") << "part";
    CHECK(run.failed() == rec.path / "lio_result_3_failed");
    CHECK(fs::exists(rec.path / "lio_result_3_failed" / "part.txt"));

    for (const bool saving : {false, true})
    {
        REQUIRE(run.start(rec.path, ""));
        if (saving)
            std::ofstream(run.begin_result() / "part.txt") << "part";
        CHECK_FALSE(run.stopped());
    }
    CHECK(names_in(rec.path) == std::vector<std::string>{"lio_result_0", "lio_result_1", "lio_result_2_failed", "lio_result_3_failed"});
    CHECK(fs::exists(rec.path / "lio_result_0" / "mine.txt"));

    // a result another program made meanwhile stays as it is
    REQUIRE(run.start(rec.path, ""));
    fs::create_directories(rec.path / "lio_result_4");
    CHECK(run.begin_result() == rec.path / "lio_result_5");
    CHECK_FALSE(run.stopped());
    CHECK(fs::exists(rec.path / "lio_result_4"));
    CHECK_FALSE(fs::exists(rec.path / "lio_result_5"));
}

#ifdef _WIN32
TEST_CASE("run folder: a log another program has open is copied into the result, and what stays behind is named")
{
    const Folder rec("held");
    RunLogFile log;
    RunFolder run(log);
    const auto held = [&](int number) {
        const fs::path running = rec.path / ("lio_result_" + std::to_string(number) + "_running");
        return std::ifstream(logs_in(running).at(0)); // open: it can be neither renamed nor deleted
    };

    REQUIRE(run.start(rec.path, ""));
    log.write(LogLevel::Info, "first");
    std::ifstream reader = held(0);
    const fs::path result = run.begin_result();
    log.write(LogLevel::Info, "second");
    run.finished();
    const std::string text = text_of(logs_in(result).at(0));
    CHECK(text.find("first") < text.find("second"));
    CHECK(text.find("second") != std::string::npos);
    CHECK(run.problem().find("lio_result_0_running could not be deleted") != std::string::npos);
    CHECK(names_in(rec.path) == std::vector<std::string>{"lio_result_0", "lio_result_0_running"});
    reader.close();

    for (const bool stopped : {false, true}) // the other program is done before the run is: nothing stays behind
    {
        REQUIRE(run.start(rec.path, ""));
        CHECK(run.problem().empty());
        std::ifstream other = held(1 + stopped);
        run.begin_result();
        other.close();
        if (stopped)
            CHECK_FALSE(run.stopped());
        else
            run.finished();
        CHECK(run.problem().empty());
    }
    CHECK(names_in(rec.path) == std::vector<std::string>{"lio_result_0", "lio_result_0_running", "lio_result_1"});
}
#endif

TEST_CASE("run result: a window record another run left in the folder is not used beside the feature table, and other settings are named")
{
    const Folder rec("mixed_run"), out("mixed");
    REQUIRE(write_still_recording(rec.path));
    GuiViewModel model;
    AnalysisOptions analysis;
    analysis.window_terms = true;
    model.set_analysis(analysis);
    REQUIRE(model.pick_recording(rec.path.string()));
    REQUIRE(model.start_run());
    model.wait_for_run();
    REQUIRE(model.status().state == RunState::Finished);
    const fs::path with_terms = rec.path / "lio_result_0";
    const RunResult table = read_run_result(with_terms);
    fs::path record_folder;
    WindowRecord record;
    WindowRecordManifest manifest;
    std::string why;
    REQUIRE(find_window_record(with_terms, record_folder, why));
    REQUIRE(read_window_record(record_folder, record, manifest, why));
    const std::vector<ResultWindow> windows = windows_of_record(record);
    CHECK(other_run_than(table.windows, windows) == "");
    CHECK(table.recording.size() == 2);
    CHECK(table.solver_readings.has_value());

    // a record another run left in the folder is not used beside the feature table; without a table it is, and settings
    // that are not its own are named
    CHECK_FALSE(says(table, "another run"));
    CHECK_FALSE(says(table, "is the run's"));
    const fs::path mixed = out.path / "mixed";
    fs::copy(with_terms, mixed, fs::copy_options::recursive);
    fs::remove_all(mixed / record_folder.filename());
    WindowRecord other = record;
    other.rows[1].first_time_s += 0.001;
    other.rows[1].last_time_s += 0.001;
    OdometryConfig other_settings = table.settings;
    other_settings.decimation += 0.01;
    REQUIRE(FolderWindowRecordSink(mixed, other_settings).write(other, why));
    const RunResult two = read_run_result(mixed);
    CHECK(says(two, "it is another run's: window 2 has another time in the feature table"));
    CHECK(two.recording.empty());
    CHECK_FALSE(two.solver_readings.has_value());
    fs::remove(mixed / "window_features.csv");
    fs::remove(mixed / "window_terms.csv");
    fs::remove(mixed / "probe_rows.csv");
    const RunResult alone = read_run_result(mixed);
    CHECK(alone.windows.size() == record.rows.size());
    CHECK(says(alone, "made with other odometry settings"));
    std::vector<ResultWindow> fewer = windows;
    fewer.pop_back();
    CHECK(other_run_than(windows, fewer).find(" windows, the feature table has ") != std::string::npos);
}

TEST_CASE("run log: a run's result folder holds its log and can be reported on alone; the command line's log says the same")
{
    const Folder rec("runs"), out("runs_cmd");
    REQUIRE(write_still_recording(rec.path));
    const fs::path settings = out.path / "settings.toml";
    std::ofstream(settings, std::ios::binary) << "[loop_closure]\nuse_loop_closure = true\n";
    const auto run = [&](bool terms) {
        GuiViewModel model;
        AnalysisOptions analysis;
        analysis.window_terms = terms;
        model.set_analysis(analysis);
        REQUIRE(model.load_parameters(settings.string()));
        REQUIRE(model.pick_recording(rec.path.string()));
        REQUIRE(model.start_run());
        model.wait_for_run();
        INFO(model.status().reason);
        REQUIRE(model.status().state == RunState::Finished);
    };
    run(false);
    run(true);
    const fs::path plain = rec.path / "lio_result_0", with_terms = rec.path / "lio_result_1";
    REQUIRE(logs_in(plain).size() == 1);
    const std::string log = text_of(logs_in(plain)[0]);
    INFO(log);
    CHECK(log.find("settings: settings.toml") != std::string::npos);
    CHECK(log.find("[stage] Loop closure") != std::string::npos);
    CHECK(log.find("stage durations") != std::string::npos);
    CHECK(log.find("sha256 ") != std::string::npos);
    // no folder above the recording's
    const std::string above = fs::temp_directory_path().parent_path().filename().string();
    CHECK(log.find("\\" + above + "\\") == std::string::npos);
    CHECK(log.find("/" + above + "/") == std::string::npos);

    // the report needs only the folder
    const auto load = [](const auto &folder, const auto &params, const auto &named) { return read_run_result(folder, params, named); };
    std::ostringstream report, problem;
    CHECK(run_report_command({"report", plain.string()}, load, report, problem) == 0);
    INFO(problem.str());
    CHECK(report.str().find("windows read from the window record record_") != std::string::npos);
    CHECK(report.str().find("recording: lidar lidar0000.laz") != std::string::npos);
    CHECK(report.str().find("from the log: stage durations") != std::string::npos);
    CHECK(report.str().find("loop closure (read from the results file): not applied") != std::string::npos);

    // what the feature table and the record both hold is equal (the table writes 9 digits)
    const RunResult table = read_run_result(with_terms);
    CHECK(table.windows_from == "window_features.csv");
    fs::path record_folder;
    WindowRecord record;
    WindowRecordManifest manifest;
    std::string why;
    REQUIRE(find_window_record(with_terms, record_folder, why));
    REQUIRE(read_window_record(record_folder, record, manifest, why));
    CHECK(record.recording.size() == 2);
    const std::vector<ResultWindow> windows = windows_of_record(record);
    REQUIRE(windows.size() == table.windows.size());
    int compared = 0;
    for (std::size_t k = 0; k < windows.size(); k++)
    {
        CHECK(windows[k].window == table.windows[k].window);
        CHECK(windows[k].time_s == doctest::Approx(table.windows[k].time_s).epsilon(1e-7));
        for (const auto &[column, text] : windows[k].columns)
        {
            CAPTURE(windows[k].window);
            CAPTURE(column);
            const auto a = windows[k].value(column), b = table.windows[k].value(column);
            if (a && b)
                CHECK(*a == doctest::Approx(*b).epsilon(1e-7));
            else if (table.windows[k].columns.contains(column) && !a)
                CHECK(text == table.windows[k].text(column));
            compared += table.windows[k].columns.contains(column);
        }
    }
    CHECK(compared > 15 * static_cast<int>(windows.size()));

#ifdef _WIN32
    wchar_t own[MAX_PATH];
    REQUIRE(GetModuleFileNameW(nullptr, own, MAX_PATH) > 0);
    const fs::path cmd = fs::path(own).parent_path() / "dMapper-cmd.exe";
    if (!fs::exists(cmd))
    {
        MESSAGE("dMapper-cmd.exe not built beside the tests: its log is not checked");
        return;
    }
    const fs::path result = out.path / "lio_result_7"; // named as the window's, a number apart
    const std::string command = "\"\"" + cmd.string() + "\" \"" + rec.path.string() + "\" \"" + settings.string() + "\" \"" + result.string() + "\" >nul 2>&1\"";
    REQUIRE(std::system(command.c_str()) == 0);
    REQUIRE(logs_in(result).size() == 1);
    const auto window = messages_of(logs_in(plain)[0]), line = messages_of(logs_in(result)[0]);
    std::vector<std::string> only_window, only_line;
    std::set_difference(window.begin(), window.end(), line.begin(), line.end(), std::back_inserter(only_window));
    std::set_difference(line.begin(), line.end(), window.begin(), window.end(), std::back_inserter(only_line));
    CHECK(only_window == std::vector<std::string>{});
    CHECK(only_line == std::vector<std::string>{"step_#_done"});

    // a run that fails leaves its log and its settings
    fs::remove(rec.path / "imu0000.csv");
    const fs::path failed = out.path / "failed";
    const std::string failing = "\"\"" + cmd.string() + "\" \"" + rec.path.string() + "\" \"" + settings.string() + "\" \"" + failed.string() + "\" >nul 2>&1\"";
    CHECK(std::system(failing.c_str()) == 1);
    CHECK(names_in(failed).size() == 2);
    REQUIRE(logs_in(failed).size() == 1);
    CHECK(text_of(logs_in(failed)[0]).find("ERROR") != std::string::npos);
    const RunResult of_failed = read_run_result(plain, std::nullopt, logs_in(failed)[0]);
    CHECK(says(of_failed, "is the log of a run that did not finish"));
#endif
}

#ifdef _WIN32
TEST_CASE("run outputs: the window's result and the command line's are the same, file by file, with the tables asked for too")
{
    const Folder rec("outputs"), out("outputs_cmd");
    REQUIRE(write_still_recording(rec.path));
    wchar_t own[MAX_PATH];
    REQUIRE(GetModuleFileNameW(nullptr, own, MAX_PATH) > 0);
    const fs::path cmd = fs::path(own).parent_path() / "dMapper-cmd.exe";
    if (!fs::exists(cmd))
    {
        MESSAGE("dMapper-cmd.exe not built beside the tests: the results are not compared");
        return;
    }
    const fs::path settings = out.path / "settings.toml", result = out.path / "lio_result_7";
    std::ofstream(settings, std::ios::binary) << "[loop_closure]\nuse_loop_closure = true\n[lidar_odometry_debug_info]\n"
                                                 "log_window_terms = true\nlog_iteration_convergence = true\n";
    GuiViewModel model;
    AnalysisOptions analysis; // the window takes these from its Analysis menu, not from the file
    analysis.window_terms = analysis.iteration_convergence = true;
    model.set_analysis(analysis);
    REQUIRE(model.load_parameters(settings.string()));
    REQUIRE(model.pick_recording(rec.path.string()));
    REQUIRE(model.start_run());
    model.wait_for_run();
    REQUIRE(model.status().state == RunState::Finished);
    const std::string command = "\"\"" + cmd.string() + "\" \"" + rec.path.string() + "\" \"" + settings.string() + "\" \"" + result.string() + "\" >nul 2>&1\"";
    REQUIRE(std::system(command.c_str()) == 0);

    const auto window = files_of_result(rec.path / "lio_result_0"), line = files_of_result(result);
    CHECK(window.contains("window_iterations.csv"));
    CHECK(window.contains("probe_rows.csv"));
    CHECK(window.contains("record_<time>/window_record.csv"));
    for (const auto &[name, text] : line)
    {
        CAPTURE(name);
        CHECK(window.contains(name));
    }
    for (const auto &[name, text] : window)
    {
        CAPTURE(name);
        REQUIRE(line.contains(name));
        CHECK((text == line.at(name)));
    }
}
#endif

#ifdef _WIN32
TEST_CASE("run outputs: the command line ends with 1 when a file of the result could not be written, with 0 when all are there")
{
    const Folder rec("exit_code"), out("exit_code_out");
    REQUIRE(write_still_recording(rec.path));
    wchar_t own[MAX_PATH];
    REQUIRE(GetModuleFileNameW(nullptr, own, MAX_PATH) > 0);
    const fs::path cmd = fs::path(own).parent_path() / "dMapper-cmd.exe";
    if (!fs::exists(cmd))
    {
        MESSAGE("dMapper-cmd.exe not built beside the tests: its exit code is not checked");
        return;
    }
    const fs::path settings = out.path / "settings.toml";
    std::ofstream(settings, std::ios::binary) << "[loop_closure]\nuse_loop_closure = false\n";
    const auto exit_code = [&](const fs::path &result) {
        return std::system(("\"\"" + cmd.string() + "\" \"" + rec.path.string() + "\" \"" + settings.string() + "\" \"" + result.string() + "\" >nul 2>&1\"").c_str());
    };
    CHECK(exit_code(out.path / "whole") == 0);
    fs::create_directories(out.path / "part" / "session_poses.mrp" / "in the way"); // a folder where the file goes
    CHECK(exit_code(out.path / "part") == 1);
    REQUIRE(logs_in(out.path / "part").size() == 1);
    CHECK(text_of(logs_in(out.path / "part")[0]).find("The result is not complete, this could not be saved") != std::string::npos);
}
#endif
