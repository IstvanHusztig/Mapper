#include "run_result_folder.h"
#include "loop_closure_summary_json.h"
#include "result_layout.h"

#include "odometry_snapshot_file.h"
#include "probe_rows_csv.h"
#include "result_places.h"
#include "run_log_file.h"
#include "toml_config_repository.h"
#include "window_record_file.h"

#include <algorithm>
#include <fstream>
#include <iostream>
#include <sstream>
#include <set>
#include <stdexcept>

namespace fs = std::filesystem;

namespace
{
    std::vector<ResultWindow> read_features(const fs::path &file)
    {
        std::vector<std::string> header;
        const auto lines = read_csv_lines(file, header);
        if (header.size() < 3 || header[0] != "window" || header[1] != "time_s" || header[2] != "duration_s")
            throw std::runtime_error(file.string() + ": not a window_features.csv (it starts with window,time_s,duration_s)");
        std::vector<ResultWindow> out;
        for (const auto &f : lines)
        {
            if (f.size() != header.size())
                throw std::runtime_error(file.string() + ": a line with " + std::to_string(f.size()) + " fields, the header has " +
                                         std::to_string(header.size()));
            ResultWindow w;
            for (size_t i = 0; i < header.size(); i++)
                w.columns[header[i]] = f[i];
            const auto window = w.value("window"), time = w.value("time_s"), duration = w.value("duration_s");
            if (!window || !time || !duration)
                throw std::runtime_error(file.string() + ": a line without its window, time_s or duration_s");
            w.window = int(*window);
            w.time_s = *time;
            w.duration_s = *duration;
            if (!out.empty() && w.window <= out.back().window)
                throw std::runtime_error(file.string() + ": rows of more than one invocation (window " + std::to_string(w.window) +
                                         " after window " + std::to_string(out.back().window) + ")");
            out.push_back(std::move(w));
        }
        if (out.empty())
            throw std::runtime_error(file.string() + ": no windows");
        return out;
    }

    Eigen::Affine3d pose_of(const double m[12])
    {
        Eigen::Affine3d p = Eigen::Affine3d::Identity();
        for (int r = 0; r < 3; r++)
            for (int c = 0; c < 4; c++)
                p.matrix()(r, c) = m[r * 4 + c];
        return p;
    }

    std::vector<ResultNode> read_chunk_trajectory(const fs::path &file)
    {
        std::ifstream in(file);
        if (!in)
            throw std::runtime_error(file.string() + ": cannot be read");
        std::string line;
        std::getline(in, line); // header
        std::vector<ResultNode> out;
        while (std::getline(in, line))
        {
            if (line.empty() || line == "\r")
                continue;
            std::istringstream s(line);
            double ns = 0.0, m[12];
            s >> ns;
            for (double &v : m)
                s >> v;
            if (!s)
                throw std::runtime_error(file.string() + ": a line that is not a timestamp and a 3x4 pose");
            ResultNode n;
            n.time_s = ns * 1e-9;
            n.pose = pose_of(m);
            out.push_back(n);
        }
        return out;
    }

    std::string version_info(const fs::path &file)
    {
        std::ifstream in(file);
        std::string line, out;
        bool inside = false;
        while (std::getline(in, line))
        {
            if (!line.empty() && line.back() == '\r')
                line.pop_back();
            if (!line.empty() && line[0] == '[')
            {
                inside = line == "[version_info]";
                continue;
            }
            const auto eq = line.find('=');
            if (inside && eq != std::string::npos && line.compare(0, 16, "software_version") == 0)
            {
                out = line.substr(eq + 1);
                out.erase(0, out.find_first_not_of(" \""));
                out.erase(out.find_last_not_of(" \"") + 1);
            }
        }
        return out;
    }
}

std::vector<ResultChunk> read_result_chunks(const fs::path &folder)
{
    const fs::path mrp = folder / result_layout::poses;
    std::ifstream in(mrp);
    if (!in)
        throw std::runtime_error(mrp.string() + ": cannot be read");
    size_t count = 0;
    in >> count;
    std::vector<ResultChunk> chunks;
    for (size_t c = 0; c < count; c++)
    {
        std::string name;
        double m[16];
        in >> name;
        for (double &v : m)
            in >> v;
        if (!in)
            throw std::runtime_error(mrp.string() + ": chunk " + std::to_string(c) + " is not a name and a 4x4 pose");
        // scan_lio_<n>.laz -> trajectory_lio_<n>.csv
        const std::optional<std::string> n = result_layout::chunk_of_cloud(name);
        if (!n)
            throw std::runtime_error(mrp.string() + ": chunk name '" + name + "' is not scan_lio_<n>.laz");
        ResultChunk chunk;
        chunk.pose = pose_of(m);
        chunk.nodes = read_chunk_trajectory(folder / ("trajectory_lio_" + *n + ".csv"));
        chunks.push_back(std::move(chunk));
    }
    if (chunks.empty())
        throw std::runtime_error(mrp.string() + ": no chunks");
    return chunks;
}

namespace
{
    // <date-time><extension> of <prefix><version>_<date-time><extension>, then the whole name for two of one minute
    std::pair<std::string, std::string> order_of_run_file(const fs::path &file, const std::string &prefix)
    {
        const std::string name = file.filename().string();
        const std::size_t after_version = name.find('_', prefix.size());
        return {after_version == std::string::npos ? std::string() : name.substr(after_version + 1), name};
    }
}

std::optional<fs::path> newest_run_file(const fs::path &folder, const std::string &prefix, const std::string &extension)
{
    std::optional<fs::path> newest;
    std::error_code ec;
    for (const fs::directory_entry &e : fs::directory_iterator(folder, ec))
        if (e.is_regular_file(ec) && e.path().filename().string().starts_with(prefix) && e.path().extension() == extension &&
            (!newest || order_of_run_file(*newest, prefix) < order_of_run_file(e.path(), prefix)))
            newest = e.path();
    return newest;
}

namespace
{
    // the record: the recording's files, the solver's own readings, and the windows where there is no feature table;
    // gives the hash of the odometry settings it was made with, empty when it is not used
    std::string read_record(const fs::path &folder, RunResult &r)
    {
        std::error_code ec;
        const fs::path features = folder / "window_features.csv";
        const bool has_features = fs::is_regular_file(features, ec);
        if (has_features)
        {
            r.windows = read_features(features);
            r.windows_from = "window_features.csv";
        }
        fs::path record_folder;
        WindowRecord record;
        WindowRecordManifest manifest;
        std::string why;
        if (!find_window_record(folder, record_folder, why) || !read_window_record(record_folder, record, manifest, why) || record.rows.empty())
        {
            if (!has_features)
                throw std::runtime_error(folder.string() + ": no window_features.csv, and no window record to read the windows from: " + why);
            if (!why.starts_with("no record in")) // there is one, and it can't be used
                r.not_recorded.push_back("the window record (" + why + ")");
            return "";
        }
        std::vector<ResultWindow> windows = windows_of_record(record);
        if (has_features)
            if (const std::string other = other_run_than(r.windows, windows); !other.empty())
            {
                r.not_recorded.push_back("the window record (it is another run's: " + other + ")");
                return "";
            }
        r.recording = record.recording;
        std::vector<std::optional<WindowReadings>> readings;
        for (const WindowRecordRow &row : record.rows)
            readings.push_back(row.readings);
        if (std::any_of(readings.begin(), readings.end(), [](const auto &x) { return x.has_value(); }))
            r.solver_readings = std::move(readings);
        if (!has_features)
        {
            r.windows = std::move(windows);
            r.windows_from = "the window record " + record_folder.filename().string();
        }
        return manifest.settings_hash;
    }

    // the per-term rows: the folder's own table (not a replay's prefixed one beside it), else its own row form
    void read_term_rows(const fs::path &folder, RunResult &r)
    {
        std::error_code ec;
        const fs::path terms = folder / "window_terms.csv", rows = folder / "probe_rows.csv";
        if (fs::is_regular_file(terms, ec))
            r.term_rows = load_probe_input(terms);
        else if (fs::is_regular_file(rows, ec))
            r.term_rows = read_probe_rows_csv(rows);
        r.terms_recorded = !r.term_rows.empty();
        if (!r.terms_recorded)
        {
            r.not_recorded.push_back("per-term rows (the per-term table option was off for this run)");
            return;
        }
        std::set<int> windows;
        for (const ResultWindow &w : r.windows)
            windows.insert(w.window);
        std::set<std::string> runs;
        for (const ProbeRow &row : r.term_rows)
        {
            runs.insert(row.producer + "/" + row.run);
            if (row.window && !windows.count(*row.window))
                throw std::runtime_error(folder.string() + ": rows of more than one invocation (per-term rows of window " +
                                         std::to_string(*row.window) + ", which the feature table does not have)");
        }
        if (runs.size() > 1)
            throw std::runtime_error(folder.string() + ": rows of more than one invocation (" + std::to_string(runs.size()) + " runs in the per-term rows)");
    }

    void read_settings(const fs::path &params, RunResult &r)
    {
        std::error_code ec;
        TomlConfigRepository repository;
        RunPaths paths;
        GuiPreferences gui;
        // the settings loader writes its version check to stdout; the report's output must hold the report only
        std::ostringstream loader_text;
        bool loaded = false;
        {
            struct ConsoleBack // std::cout gets its own buffer back also when the loader throws
            {
                std::streambuf *console;
                ~ConsoleBack() { std::cout.rdbuf(console); }
            } back{std::cout.rdbuf(loader_text.rdbuf())};
            loaded = fs::is_regular_file(params, ec) && repository.load(params.string(), r.settings, paths, gui);
        }
        if (loader_text.str().find("WARNING") != std::string::npos)
            r.not_recorded.push_back("a settings file of another version (the loader: " + loader_text.str().substr(loader_text.str().find("WARNING")) + ")");
        if (!loaded)
            throw std::runtime_error(params.string() + ": the parameters file cannot be read");
        r.settings_read = true;
        r.settings_version = version_info(params);
    }

    // the solver's own readings, where the run saved its odometry snapshot (the loop closure reads these)
    void read_snapshot_readings(const fs::path &folder, RunResult &r)
    {
        std::error_code ec;
        const fs::path snapshot = folder / "odometry_snapshot.bin";
        if (fs::is_regular_file(snapshot, ec))
        {
            OdometrySnapshot s;
            std::string why;
            if (read_odometry_snapshot(snapshot, r.settings, s, why))
            {
                std::vector<std::optional<WindowReadings>> readings;
                for (const Window &w : s.windows)
                    readings.push_back(w.readings);
                if (std::any_of(readings.begin(), readings.end(), [](const auto &x) { return x.has_value(); }))
                    r.solver_readings = std::move(readings);
            }
            else if (!r.solver_readings)
                r.not_recorded.push_back("the solver's own readings (odometry_snapshot.bin: " + why + ")");
        }
        if (!r.solver_readings)
            r.not_recorded.push_back("the solver's own readings (no window record or odometry snapshot with them): weak runs from the table's readings");
    }

    void read_log(const fs::path &log, RunResult &r)
    {
        std::ifstream in(log);
        if (!in)
            throw std::runtime_error(log.string() + ": the log cannot be read");
        std::string line;
        while (std::getline(in, line))
        {
            if (!line.empty() && line.back() == '\r')
                line.pop_back();
            r.log_lines.push_back(line);
        }
        r.log_given = true;
        // a run logs its stages' durations once its result is saved
        if (std::none_of(r.log_lines.begin(), r.log_lines.end(), [](const std::string &l) { return l.find("stage durations: ") != std::string::npos; }))
            r.not_recorded.push_back("the result's own log, perhaps: " + log.filename().string() + " is the log of a run that did not finish");
    }
}

RunResult read_run_result(const fs::path &folder, const std::optional<fs::path> &params, const std::optional<fs::path> &log)
{
    RunResult r;
    std::error_code ec;
    if (!fs::is_directory(folder, ec))
        throw std::runtime_error(folder.string() + ": not a result folder");
    r.run = fs::absolute(folder).filename().string();
    const std::string record_settings = read_record(folder, r);
    read_term_rows(folder, r);

    const std::optional<fs::path> settings = params ? params : newest_run_file(folder, "dMapper_params_", ".toml");
    if (!settings)
        throw std::runtime_error(folder.string() + ": no parameters file (dMapper_params_*.toml) in the folder; name one with --params");
    read_settings(*settings, r);
    if (!record_settings.empty() && record_settings != this_build_run_info("", r.settings).settings_hash)
        r.not_recorded.push_back("whether " + settings->filename().string() +
                                 " is the run's: the window record was made with other odometry settings, or by another version of dMapper");
    read_snapshot_readings(folder, r);

    r.trajectory = place_chunks(read_result_chunks(folder));
    if (r.trajectory.empty())
        throw std::runtime_error(folder.string() + ": the trajectory files hold no nodes");

    if (const std::optional<fs::path> results = newest_run_file(folder, "dMapper_results_", ".json"))
    {
        std::string why;
        r.loop_closure = read_loop_closure_summary(*results, why);
        if (!why.empty())
            r.not_recorded.push_back("the loop edges in the results file (" + why + ")");
    }
    if (const std::optional<fs::path> own = log ? log : newest_run_file(folder, run_log_prefix, ".txt"))
        read_log(*own, r);
    else
        r.not_recorded.push_back(std::string("the log (none named, none in the folder): ") + (r.loop_closure ? "" : "the applied loop edges and ") +
                                 "the passage fit's outcome");
    return r;
}
