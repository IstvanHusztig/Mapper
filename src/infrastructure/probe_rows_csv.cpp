#include "probe_rows_csv.h"

#include "odometry_snapshot_file.h"

#include <build_info.h>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>

namespace fs = std::filesystem;

namespace
{
    // one CSV line into fields; a field in double quotes may hold commas and "" for a quote (Python's csv module)
    std::vector<std::string> split_csv(const std::string &line)
    {
        std::vector<std::string> out;
        std::string field;
        bool quoted = false;
        for (size_t i = 0; i < line.size(); i++)
        {
            const char c = line[i];
            if (quoted)
            {
                if (c == '"' && i + 1 < line.size() && line[i + 1] == '"')
                {
                    field += '"';
                    i++;
                }
                else if (c == '"')
                    quoted = false;
                else
                    field += c;
            }
            else if (c == '"')
                quoted = true;
            else if (c == ',')
            {
                out.push_back(field);
                field.clear();
            }
            else if (c != '\r')
                field += c;
        }
        out.push_back(field);
        return out;
    }

    std::string csv_field(const std::string &s)
    {
        if (s.find_first_of(",\"\n") == std::string::npos)
            return s;
        std::string q = "\"";
        for (char c : s)
            q += c == '"' ? std::string("\"\"") : std::string(1, c);
        return q + "\"";
    }

    // shortest text that reads back as the same double
    std::string exact(double v)
    {
        char buf[64];
        const auto r = std::to_chars(buf, buf + sizeof(buf), v);
        return std::string(buf, r.ptr);
    }

    double number(const std::string &text, const fs::path &file, const char *column)
    {
        double v = 0.0;
        const auto r = std::from_chars(text.data(), text.data() + text.size(), v);
        if (r.ec != std::errc() || r.ptr != text.data() + text.size())
        {
            // from_chars does not read "inf"/"nan" spelled as Python writes them
            if (text == "inf")
                return INFINITY;
            if (text == "-inf")
                return -INFINITY;
            if (text == "nan")
                return NAN;
            throw std::runtime_error(file.string() + ": '" + text + "' in column " + column + " is not a number");
        }
        return v;
    }

    std::optional<int> optional_int(const std::string &text, const fs::path &file, const char *column)
    {
        if (text.empty())
            return std::nullopt;
        return static_cast<int>(number(text, file, column));
    }

    std::optional<double> optional_double(const std::string &text, const fs::path &file, const char *column)
    {
        if (text.empty())
            return std::nullopt;
        return number(text, file, column);
    }

    std::vector<std::vector<std::string>> read_lines(const fs::path &file, std::vector<std::string> &header)
    {
        std::ifstream in(file, std::ios::binary);
        if (!in)
            throw std::runtime_error(file.string() + ": cannot be read");
        std::string line;
        if (!std::getline(in, line))
            throw std::runtime_error(file.string() + ": empty");
        header = split_csv(line);
        std::vector<std::vector<std::string>> lines;
        while (std::getline(in, line))
            if (!line.empty() && line != "\r")
                lines.push_back(split_csv(line));
        return lines;
    }

    bool ends_with(const std::string &s, const std::string &tail) { return s.size() >= tail.size() && s.compare(s.size() - tail.size(), tail.size(), tail) == 0; }
}

std::vector<std::vector<std::string>> read_csv_lines(const fs::path &file, std::vector<std::string> &header) { return read_lines(file, header); }

void write_probe_rows_header(std::ostream &out)
{
    const auto &columns = probe_row_columns();
    for (size_t i = 0; i < columns.size(); i++)
        out << (i ? "," : "") << columns[i];
    out << "\n";
}

void write_probe_rows_csv(const fs::path &file, const std::vector<ProbeRow> &rows)
{
    std::ofstream out(file, std::ios::binary);
    if (!out)
        throw std::runtime_error(file.string() + ": cannot be written");
    write_probe_rows_header(out);
    append_probe_rows(out, rows);
    if (!out)
        throw std::runtime_error(file.string() + ": writing failed");
}

void append_probe_rows(std::ostream &out, const std::vector<ProbeRow> &rows)
{
    const auto opt_int = [](const std::optional<int> &v) { return v ? std::to_string(*v) : std::string(); };
    const auto opt_double = [](const std::optional<double> &v) { return v ? exact(*v) : std::string(); };
    for (const ProbeRow &r : rows)
    {
        out << csv_field(r.producer) << ',' << csv_field(r.run) << ',' << csv_field(r.settings_hash) << ',' << csv_field(r.commit) << ','
            << csv_field(r.stage) << ',' << opt_int(r.level) << ',' << opt_int(r.update) << ',' << opt_int(r.window) << ','
            << csv_field(r.state) << ',' << opt_int(r.iteration) << ',' << opt_double(r.t0) << ',' << opt_double(r.t1) << ','
            << csv_field(r.probe) << ',' << csv_field(r.source) << ',' << csv_field(r.item) << ',' << csv_field(r.unknown) << ','
            << csv_field(r.quantity) << ',' << exact(r.value) << ',' << csv_field(r.unit) << "\n";
    }
}

ProbeRunInfo this_build_run_info(const std::string &run, const OdometryConfig &config)
{
    ProbeRunInfo info;
    info.run = run;
    char hex[17];
    std::snprintf(hex, sizeof(hex), "%016llx", static_cast<unsigned long long>(odometry_settings_hash(config)));
    info.settings_hash = hex;
    info.commit = DMAPPER_GIT_COMMIT;
    if (std::string(DMAPPER_GIT_UNCOMMITTED_CHANGES) == "true")
        info.commit += "+changes";
    return info;
}

std::vector<ProbeRow> read_probe_rows_csv(const fs::path &file)
{
    std::vector<std::string> header;
    const auto lines = read_lines(file, header);
    const auto &columns = probe_row_columns();
    if (header.size() != columns.size() || !std::equal(columns.begin(), columns.end(), header.begin()))
        throw std::runtime_error(file.string() + ": not a probe rows file (its columns differ from the row form)");
    std::vector<ProbeRow> rows;
    rows.reserve(lines.size());
    for (const auto &f : lines)
    {
        if (f.size() != columns.size())
            throw std::runtime_error(file.string() + ": a line with " + std::to_string(f.size()) + " fields");
        ProbeRow r;
        r.producer = f[0];
        r.run = f[1];
        r.settings_hash = f[2];
        r.commit = f[3];
        r.stage = f[4];
        r.level = optional_int(f[5], file, "level");
        r.update = optional_int(f[6], file, "update");
        r.window = optional_int(f[7], file, "window");
        r.state = f[8];
        r.iteration = optional_int(f[9], file, "iteration");
        r.t0 = optional_double(f[10], file, "t0");
        r.t1 = optional_double(f[11], file, "t1");
        r.probe = f[12];
        r.source = f[13];
        r.item = f[14];
        r.unknown = f[15];
        r.quantity = f[16];
        r.value = number(f[17], file, "value");
        r.unit = f[18];
        rows.push_back(std::move(r));
    }
    return rows;
}

std::vector<ProbeRow> read_window_terms_csv(const fs::path &file, const ProbeRunInfo &run)
{
    std::vector<std::string> header;
    const auto lines = read_lines(file, header);
    if (header.size() < 7 || header[0] != "window" || header[1] != "time_s" || header[2] != "state" || header[3] != "term")
        throw std::runtime_error(file.string() + ": not a window_terms.csv (its first columns are not window, time_s, state, term)");
    std::map<std::string, size_t> col;
    for (size_t i = 0; i < header.size(); i++)
        col[header[i]] = i;
    // each weight / pull column with its motion and direction
    struct Value
    {
        size_t column;
        std::string quantity, unknown, unit;
    };
    std::vector<Value> values;
    static const char *directions[kTermDirections] = {"along", "sideways", "vertical"};
    for (const char *kind : {"weight", "pull"})
        for (int m = 0; m < kTermMotions; m++)
            for (int d = 0; d < kTermDirections; d++)
            {
                const std::string name = std::string(kind) + "_" + term_motion_name(m) + "_" + directions[d];
                const auto it = col.find(name);
                if (it == col.end())
                    continue;
                const bool weight = kind[0] == 'w', turn = m == 3;
                values.push_back({it->second, std::string(kind) + "_" + term_motion_name(m), term_unknown_name(m, d),
                                  weight ? (turn ? "1/deg2" : "1/m2") : (turn ? "deg" : "m")});
            }
    std::vector<ProbeRow> rows;
    for (const auto &f : lines)
    {
        if (f.size() != header.size())
            throw std::runtime_error(file.string() + ": a line with " + std::to_string(f.size()) + " fields, the header has " +
                                     std::to_string(header.size()));
        ProbeRow base;
        base.producer = "odometry";
        base.run = run.run;
        base.settings_hash = run.settings_hash;
        base.commit = run.commit;
        base.stage = "odometry";
        base.window = optional_int(f[0], file, "window");
        base.state = f[2];
        base.t0 = base.t1 = number(f[1], file, "time_s");
        base.probe = "window_terms";
        base.source = f[3];
        const auto add = [&](const std::string &quantity, const std::string &text, const std::string &unit, const std::string &unknown)
        {
            if (text.empty())
                return;
            const double v = number(text, file, quantity.c_str());
            if (!std::isfinite(v))
                return;
            ProbeRow r = base;
            r.quantity = quantity;
            r.value = v;
            r.unit = unit;
            r.unknown = unknown;
            rows.push_back(std::move(r));
        };
        for (const auto &[name, unit] : {std::pair<const char *, const char *>{"in_total", "1"}, {"cost", "1"}, {"residuals", "residuals"}})
            if (const auto it = col.find(name); it != col.end())
                add(name, f[it->second], unit, "");
        for (const Value &v : values)
            add(v.quantity, f[v.column], v.unit, v.unknown);
    }
    return rows;
}

std::vector<ProbeRow> read_window_directions_csv(const fs::path &file, const ProbeRunInfo &run)
{
    std::vector<std::string> header;
    const auto lines = read_lines(file, header);
    std::map<std::string, size_t> col;
    for (size_t i = 0; i < header.size(); i++)
        col[header[i]] = i;
    for (const char *needed : {"window", "time_s", "along_x", "along_y", "result_move_x", "result_move_y"})
        if (!col.count(needed))
            throw std::runtime_error(file.string() + ": not a window_features.csv (no column " + needed + ")");
    std::vector<ProbeRow> rows;
    for (const auto &f : lines)
    {
        if (f.size() != header.size())
            throw std::runtime_error(file.string() + ": a line with " + std::to_string(f.size()) + " fields, the header has " +
                                     std::to_string(header.size()));
        const auto value = [&](const char *name) { return f[col.at(name)].empty() ? NAN : number(f[col.at(name)], file, name); };
        const auto window = optional_int(f[col.at("window")], file, "window");
        if (!window)
            continue;
        const double duration = col.count("duration_s") ? value("duration_s") : NAN;
        const auto add = window_direction_rows(run, *window, value("time_s"), duration, value("along_x"), value("along_y"),
                                               std::hypot(value("result_move_x"), value("result_move_y")));
        rows.insert(rows.end(), add.begin(), add.end());
    }
    return rows;
}

ProbeRunInfo result_run_info(const fs::path &folder)
{
    ProbeRunInfo info;
    info.run = folder.filename().string();
    std::error_code ec;
    for (const auto &entry : fs::directory_iterator(folder, ec))
    {
        const std::string name = entry.path().filename().string();
        if (name.rfind("dMapper_results_", 0) != 0 || entry.path().extension() != ".json")
            continue;
        std::ifstream in(entry.path());
        const nlohmann::json j = nlohmann::json::parse(in, nullptr, false);
        if (j.is_discarded() || !j.contains("build_info"))
            break;
        const auto &b = j["build_info"];
        if (b.contains("git_commit") && b["git_commit"].is_string())
        {
            info.commit = b["git_commit"].get<std::string>();
            if (b.contains("git_uncommitted_changes") && b["git_uncommitted_changes"].is_string() && b["git_uncommitted_changes"] == "true")
                info.commit += "+changes";
        }
        break;
    }
    return info;
}

namespace
{
    // a window_terms.csv and, where it is there, the window_features.csv of the same prefix beside it
    std::vector<ProbeRow> with_directions(const fs::path &terms, const ProbeRunInfo &run)
    {
        std::vector<ProbeRow> rows = read_window_terms_csv(terms, run);
        const std::string name = terms.filename().string();
        if (!ends_with(name, "window_terms.csv"))
            return rows; // a table under another name: no features file of its prefix
        const fs::path features = terms.parent_path() / (name.substr(0, name.size() - std::string("window_terms.csv").size()) + "window_features.csv");
        std::error_code ec;
        if (fs::is_regular_file(features, ec))
        {
            const auto d = read_window_directions_csv(features, run);
            rows.insert(rows.end(), d.begin(), d.end());
        }
        return rows;
    }
}

std::vector<ProbeRow> load_probe_input(const fs::path &input)
{
    std::error_code ec;
    if (fs::is_directory(input, ec))
    {
        if (fs::is_regular_file(input / "probe_rows.csv", ec))
            return read_probe_rows_csv(input / "probe_rows.csv");
        if (fs::is_regular_file(input / "window_terms.csv", ec))
            return with_directions(input / "window_terms.csv", result_run_info(input));
        // a capture's folder: the replays' <params name>_probe_rows.csv, when there is exactly one
        std::vector<fs::path> replays;
        for (const auto &entry : fs::directory_iterator(input, ec))
            if (entry.is_regular_file() && ends_with(entry.path().filename().string(), "_probe_rows.csv"))
                replays.push_back(entry.path());
        if (replays.size() == 1)
            return read_probe_rows_csv(replays.front());
        if (replays.size() > 1)
        {
            std::sort(replays.begin(), replays.end());
            std::string names;
            for (const fs::path &r : replays)
                names += (names.empty() ? "" : ", ") + r.filename().string();
            throw std::runtime_error(input.string() + ": holds several replays' rows (" + names + "); name the file");
        }
        throw std::runtime_error(input.string() + ": holds neither probe_rows.csv, window_terms.csv nor a replay's *_probe_rows.csv (a run "
                                                  "made with the per-term table option on writes them)");
    }
    if (!fs::is_regular_file(input, ec))
        throw std::runtime_error(input.string() + ": no such file or folder");
    // a per-term table by its header (whatever its name), else the row form
    std::string first;
    {
        std::ifstream in(input, std::ios::binary);
        std::getline(in, first);
    }
    if (first.rfind("window,time_s,state,term", 0) == 0)
    {
        // named as the sink names the run: the folder's name, and a replay's prefix (<params name>_window_terms.csv)
        ProbeRunInfo run = result_run_info(input.parent_path());
        run.run = fs::absolute(input).parent_path().filename().string();
        const std::string name = input.filename().string();
        const std::string table = "window_terms.csv";
        std::string prefix = ends_with(name, table) ? name.substr(0, name.size() - table.size()) : input.stem().string();
        if (!prefix.empty() && prefix.back() == '_')
            prefix.pop_back();
        if (!prefix.empty())
            run.run += "/" + prefix;
        return with_directions(input, run);
    }
    return read_probe_rows_csv(input);
}
