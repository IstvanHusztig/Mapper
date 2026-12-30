#include "window_record_file.h"
#include "binary_io.h"
#include "dmapper_version.h"
#include "odometry_snapshot_file.h"
#include "probe_rows_csv.h"

#include <nlohmann/json.hpp>

#include <charconv>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <fstream>
#include <functional>
#include <sstream>
#include <system_error>
#include <vector>

namespace fs = std::filesystem;

namespace
{
    const char *kRowsFile = "window_record.csv";
    const char *kNodesFile = "window_record_nodes.bin";
    const char kNodesMagic[8] = {'D', 'M', 'W', 'R', 'N', 'O', 'D', 'E'};
    const char *kManifestFile = "run_manifest.json";

    std::string number(double v)
    {
        char buf[64];
        const auto r = std::to_chars(buf, buf + sizeof(buf), v); // the shortest form that reads back exactly
        return std::string(buf, r.ptr);
    }

    bool parse(const std::string &text, double &v)
    {
        const char *end = text.data() + text.size();
        const auto r = std::from_chars(text.data(), end, v);
        return r.ec == std::errc() && r.ptr == end;
    }

    bool parse(const std::string &text, int &v)
    {
        const char *end = text.data() + text.size();
        const auto r = std::from_chars(text.data(), end, v);
        return r.ec == std::errc() && r.ptr == end;
    }

    bool parse_flag(const std::string &text, bool &v)
    {
        if (text != "0" && text != "1")
            return false;
        v = text == "1";
        return true;
    }

    // one column of window_record.csv; `reading`: a value of Window::readings (empty when the window has none);
    // `verdict`: a value of the window's verdict (schema 3; every one empty when the row has none, and a reading the
    // verdict does not have empty)
    struct Column
    {
        std::string name;
        std::function<std::string(const WindowRecordRow &)> put;
        std::function<bool(WindowRecordRow &, const std::string &)> get;
        bool reading = false;
        bool verdict = false;
    };

    const char *kVerdictFlagColumn = "verdict_bent"; // the verdict's first column: empty when the row has no verdict

    bool parse_check(const std::string &text, Check &c)
    {
        for (Check k : {Check::clear, Check::trigger, Check::not_measured})
            if (text == check_name(k))
            {
                c = k;
                return true;
            }
        return false;
    }

    std::vector<Column> verdict_columns()
    {
        std::vector<Column> c;
        // the verdict (the names of window_features.csv)
        const auto check = [&](const std::string &name, Check WindowVerdict::*at)
        {
            c.push_back({name, [at](const WindowRecordRow &r) { return std::string(check_name((*r.verdict).*at)); },
                         [at](WindowRecordRow &r, const std::string &t) { return parse_check(t, (*r.verdict).*at); }, false, true});
        };
        const auto optional = [&](const std::string &name, std::optional<double> WindowEvidence::*at)
        {
            c.push_back({name,
                         [at](const WindowRecordRow &r)
                         {
                             const std::optional<double> &v = r.verdict->evidence.*at;
                             return v ? number(*v) : std::string();
                         },
                         [at](WindowRecordRow &r, const std::string &t)
                         {
                             std::optional<double> &v = r.verdict->evidence.*at;
                             if (t.empty())
                             {
                                 v.reset();
                                 return true;
                             }
                             double d = 0.0;
                             if (!parse(t, d))
                                 return false;
                             v = d;
                             return true;
                         },
                         false, true});
        };
        check(kVerdictFlagColumn, &WindowVerdict::bent);
        check("verdict_bent_severely", &WindowVerdict::bent_severely);
        check("verdict_fast", &WindowVerdict::fast);
        check("verdict_bias_high", &WindowVerdict::bias_high);
        optional("heading_bend_deg", &WindowEvidence::heading_bend_deg);
        optional("roll_bend_deg", &WindowEvidence::roll_bend_deg);
        optional("pitch_bend_deg", &WindowEvidence::pitch_bend_deg);
        optional("speed_mps", &WindowEvidence::speed_mps);
        optional("max_bias_deg_s", &WindowEvidence::max_bias_deg_s);
        optional("velocity_chi2", &WindowEvidence::velocity_chi2);
        optional("verdict_information_ratio", &WindowEvidence::information_ratio);
        return c;
    }

    static_assert(kCarriedValues == 13, "a value was added to RecordedCarry: give it its column below and raise the record's schema");

    // the columns up to schema 3
    std::vector<Column> columns(int schema = kWindowRecordSchemaVersion)
    {
        std::vector<Column> c;
        const auto dbl = [&](const std::string &name, std::function<double &(WindowRecordRow &)> at, bool reading = false)
        {
            c.push_back({name, [at](const WindowRecordRow &r) { return number(at(const_cast<WindowRecordRow &>(r))); },
                         [at](WindowRecordRow &r, const std::string &t) { return parse(t, at(r)); }, reading});
        };
        const auto integer = [&](const std::string &name, std::function<int &(WindowRecordRow &)> at)
        {
            c.push_back({name, [at](const WindowRecordRow &r) { return std::to_string(at(const_cast<WindowRecordRow &>(r))); },
                         [at](WindowRecordRow &r, const std::string &t) { return parse(t, at(r)); }});
        };
        const auto flag = [&](const std::string &name, std::function<bool &(WindowRecordRow &)> at, bool reading = false)
        {
            c.push_back({name, [at](const WindowRecordRow &r) { return std::string(at(const_cast<WindowRecordRow &>(r)) ? "1" : "0"); },
                         [at](WindowRecordRow &r, const std::string &t) { return parse_flag(t, at(r)); }, reading});
        };
        const auto vec3 = [&](const std::string &name, std::function<Eigen::Vector3d &(WindowRecordRow &)> at, bool reading = false)
        {
            const char *axes[3] = {"_x", "_y", "_z"};
            for (int k = 0; k < 3; k++)
                dbl(name + axes[k], [at, k](WindowRecordRow &r) -> double & { return at(r)(k); }, reading);
        };
        const auto mat3 = [&](const std::string &name, std::function<Eigen::Matrix3d &(WindowRecordRow &)> at)
        {
            for (int a = 0; a < 3; a++)
                for (int b = 0; b < 3; b++)
                    dbl(name + "_" + std::to_string(a) + std::to_string(b), [at, a, b](WindowRecordRow &r) -> double & { return at(r)(a, b); });
        };

        c.push_back({"window", [](const WindowRecordRow &r) { return std::to_string(r.window + 1); },
                     [](WindowRecordRow &r, const std::string &t)
                     {
                         int w = 0;
                         if (!parse(t, w) || w < 1)
                             return false;
                         r.window = static_cast<std::size_t>(w - 1);
                         return true;
                     }});
        dbl("first_time_s", [](WindowRecordRow &r) -> double & { return r.first_time_s; });
        dbl("last_time_s", [](WindowRecordRow &r) -> double & { return r.last_time_s; });
        c.push_back({"nodes", [](const WindowRecordRow &r) { return std::to_string(r.nodes); },
                     [](WindowRecordRow &r, const std::string &t)
                     {
                         int n = 0;
                         if (!parse(t, n) || n < 0)
                             return false;
                         r.nodes = static_cast<std::size_t>(n);
                         return true;
                     }});
        integer("last_iteration", [](WindowRecordRow &r) -> int & { return r.last_iteration; });
        c.push_back({"stop_reason", [](const WindowRecordRow &r) { return std::string(lm_stop_name(r.stop)); },
                     [](WindowRecordRow &r, const std::string &t)
                     {
                         for (LmStop s : {LmStop::converged, LmStop::iteration_limit, LmStop::time_limit, LmStop::forced})
                             if (t == lm_stop_name(s))
                             {
                                 r.stop = s;
                                 return true;
                             }
                         return false;
                     }});
        integer("rejected_steps", [](WindowRecordRow &r) -> int & { return r.rejected_steps; });
        integer("steps_not_applied", [](WindowRecordRow &r) -> int & { return r.steps_not_applied; });
        integer("big_jump_nodes", [](WindowRecordRow &r) -> int & { return r.big_jump_nodes; });
        c.push_back({"handoff", [](const WindowRecordRow &r) { return std::string(r.handoff_done ? "done" : "cancelled"); },
                     [](WindowRecordRow &r, const std::string &t)
                     {
                         if (t != "done" && t != "cancelled")
                             return false;
                         r.handoff_done = t == "done";
                         return true;
                     }});
        flag("map_rebuilt", [](WindowRecordRow &r) -> bool & { return r.map_rebuilt; });
        // the window as the loop left it
        vec3("gyro_bias", [](WindowRecordRow &r) -> Eigen::Vector3d & { return r.gyro_bias.mean; });
        mat3("gyro_bias_cov", [](WindowRecordRow &r) -> Eigen::Matrix3d & { return r.gyro_bias.covariance; });
        vec3("velocity_start", [](WindowRecordRow &r) -> Eigen::Vector3d & { return r.velocity.start; });
        vec3("velocity_end", [](WindowRecordRow &r) -> Eigen::Vector3d & { return r.velocity.end; });
        mat3("velocity_end_cov", [](WindowRecordRow &r) -> Eigen::Matrix3d & { return r.velocity.end_covariance; });
        // the readings (Window::readings; the names of window_features.csv where it has them)
        dbl("information_ratio", [](WindowRecordRow &r) -> double & { return r.readings->information_ratio; }, true);
        vec3("weak_axis", [](WindowRecordRow &r) -> Eigen::Vector3d & { return r.readings->weak_axis; }, true);
        flag("at_rest", [](WindowRecordRow &r) -> bool & { return r.readings->at_rest; }, true);
        vec3("placed_move", [](WindowRecordRow &r) -> Eigen::Vector3d & { return r.readings->placed_move; }, true);
        dbl("duration_s", [](WindowRecordRow &r) -> double & { return r.readings->duration_s; }, true);
        if (schema >= 3)
            for (Column &v : verdict_columns())
                c.push_back(std::move(v));
        // what is handed on after the window
        vec3("carry_bias", [](WindowRecordRow &r) -> Eigen::Vector3d & { return r.carry.bias.mean; });
        mat3("carry_bias_cov", [](WindowRecordRow &r) -> Eigen::Matrix3d & { return r.carry.bias.covariance; });
        vec3("carry_gravity", [](WindowRecordRow &r) -> Eigen::Vector3d & { return r.carry.acc_gravity; });
        mat3("carry_offset_cov", [](WindowRecordRow &r) -> Eigen::Matrix3d & { return r.carry.acc_offset_cov; });
        dbl("carry_acc_distance", [](WindowRecordRow &r) -> double & { return r.carry.acc_distance; });
        integer("carry_stationary_windows", [](WindowRecordRow &r) -> int & { return r.carry.stationary_windows; });
        integer("carry_map_rebuilds", [](WindowRecordRow &r) -> int & { return r.carry.map_rebuilds; });
        integer("carry_acc_term_windows", [](WindowRecordRow &r) -> int & { return r.carry.acc_term_windows; });
        integer("carry_rest_windows", [](WindowRecordRow &r) -> int & { return r.carry.rest_windows; });
        flag("carry_velocity_valid", [](WindowRecordRow &r) -> bool & { return r.carry.velocity_valid; });
        vec3("carry_velocity", [](WindowRecordRow &r) -> Eigen::Vector3d & { return r.carry.velocity_mean; });
        mat3("carry_velocity_cov", [](WindowRecordRow &r) -> Eigen::Matrix3d & { return r.carry.velocity_cov; });
        dbl("carry_velocity_time_s", [](WindowRecordRow &r) -> double & { return r.carry.velocity_time_s; });
        flag("carry_first_window_at_rest", [](WindowRecordRow &r) -> bool & { return r.carry.first_window_at_rest; });
        dbl("consecutive_distance", [](WindowRecordRow &r) -> double & { return r.consecutive_distance; });
        return c;
    }

    // the columns of a record of `schema` (2 to 5)
    std::vector<Column> record_columns(int schema = kWindowRecordSchemaVersion)
    {
        std::vector<Column> c = columns(schema);
        if (schema >= 4) // the column keeps the name it had with the floor's pattern: records of schema 4 still read
            c.push_back({"floor_measured", [](const WindowRecordRow &r) { return std::string(r.readings->pattern_measured ? "1" : "0"); },
                         [](WindowRecordRow &r, const std::string &t) { return parse_flag(t, r.readings->pattern_measured); }, true});
        if (schema >= 5)
            c.push_back({"place_found_again", [](const WindowRecordRow &r) { return std::string(r.readings->place_found_again ? "1" : "0"); },
                         [](WindowRecordRow &r, const std::string &t) { return parse_flag(t, r.readings->place_found_again); }, true});
        return c;
    }

    std::vector<std::string> split(const std::string &line)
    {
        std::vector<std::string> cells;
        std::string cell;
        std::istringstream in(line);
        while (std::getline(in, cell, ','))
            cells.push_back(cell);
        if (!line.empty() && line.back() == ',')
            cells.emplace_back();
        return cells;
    }

    // a pose in the node file: x, y, z, then the rotation row by row, twelve doubles as the machine holds them
    void write_pose(binary_io::Writer &w, const Eigen::Affine3d &p)
    {
        for (int k = 0; k < 3; k++)
            w.value(p.translation()(k));
        for (int a = 0; a < 3; a++)
            for (int b = 0; b < 3; b++)
                w.value(p.linear()(a, b));
    }

    void read_pose(binary_io::Reader &r, Eigen::Affine3d &p)
    {
        p = Eigen::Affine3d::Identity();
        for (int k = 0; k < 3; k++)
            r.value(p.translation()(k));
        Eigen::Matrix3d m;
        for (int a = 0; a < 3; a++)
            for (int b = 0; b < 3; b++)
                r.value(m(a, b));
        p.linear() = m;
    }

    // which run wrote the record
    void read_run_of(const nlohmann::json &m, WindowRecordManifest &manifest)
    {
        manifest.schema_version = m.at("schema_version").get<int>();
        manifest.dmapper_version = m.at("dmapper_version").get<std::string>();
        manifest.commit = m.at("commit").get<std::string>();
        manifest.settings_hash = m.at("settings_hash").get<std::string>();
        manifest.stage = m.at("stage").get<std::string>();
    }

    nlohmann::json json_of(const std::vector<RecordedFile> &recording)
    {
        nlohmann::json out = nlohmann::json::array();
        for (const RecordedFile &f : recording)
            out.push_back({{"role", f.role}, {"name", f.name}, {"bytes", f.bytes}, {"sha256", f.sha256}});
        return out;
    }

    std::vector<RecordedFile> recording_of(const nlohmann::json &manifest)
    {
        std::vector<RecordedFile> out;
        for (const nlohmann::json &f : manifest.value("recording", nlohmann::json::array())) // not in a record from before 2026-12-24
            out.push_back({f.at("role").get<std::string>(), f.at("name").get<std::string>(), f.at("bytes").get<std::uint64_t>(),
                           f.at("sha256").get<std::string>()});
        return out;
    }
} // namespace

bool write_window_record(const fs::path &folder, const WindowRecord &record, const OdometryConfig &config, std::string &why)
{
    std::error_code ec;
    fs::create_directories(folder, ec);
    // a manifest of an earlier write goes first: until the new one is written the folder is a partial record
    fs::remove(folder / kManifestFile, ec);
    const std::vector<Column> cols = record_columns();
    {
        std::ofstream out(folder / kRowsFile, std::ios::binary);
        for (std::size_t k = 0; k < cols.size(); k++)
            out << (k ? "," : "") << cols[k].name;
        out << "\n";
        for (const WindowRecordRow &row : record.rows)
        {
            for (std::size_t k = 0; k < cols.size(); k++)
                out << (k ? "," : "")
                    << ((cols[k].reading && !row.readings) || (cols[k].verdict && !row.verdict) ? std::string() : cols[k].put(row));
            out << "\n";
        }
        out.close(); // what is still in the stream's buffer reaches the disk only here
        if (!out)
        {
            why = "cannot write " + (folder / kRowsFile).string();
            return false;
        }
    }
    {
        std::ofstream out(folder / kNodesFile, std::ios::binary);
        binary_io::Writer w(out);
        out.write(kNodesMagic, sizeof(kNodesMagic));
        w.value(static_cast<std::uint32_t>(kWindowRecordSchemaVersion));
        w.value(static_cast<std::uint64_t>(record.rows.size()));
        for (const WindowRecordRow &row : record.rows)
        {
            w.value(static_cast<std::uint32_t>(row.window + 1));
            w.value(static_cast<std::uint32_t>(row.poses.size()));
            for (const Eigen::Affine3d &p : row.poses)
                write_pose(w, p);
        }
        out.close(); // what is still in the stream's buffer reaches the disk only here
        if (!out)
        {
            why = "cannot write " + (folder / kNodesFile).string();
            return false;
        }
    }
    const ProbeRunInfo info = this_build_run_info("", config);
    nlohmann::json m;
    m["schema"] = "dMapper window record";
    m["schema_version"] = kWindowRecordSchemaVersion;
    m["dmapper_version"] = dmapper_version();
    m["commit"] = info.commit;
    m["settings_hash"] = info.settings_hash;
    m["stage"] = "odometry";
    m["n_windows"] = record.n_windows;
    m["rows"] = record.rows.size();
    m["first_window"] = record.rows.empty() ? 0 : record.rows.front().window + 1;
    m["last_window"] = record.rows.empty() ? 0 : record.rows.back().window + 1;
    m["end"] = record_end_name(record.end);
    m["files"] = {kRowsFile, kNodesFile};
    m["recording"] = json_of(record.recording);
    // written last, in one step: a folder without it is a partial record
    const fs::path tmp = folder / (std::string(kManifestFile) + ".tmp");
    {
        std::ofstream out(tmp, std::ios::binary);
        out << m.dump(2) << "\n";
        out.close(); // what is still in the stream's buffer reaches the disk only here
        if (!out)
        {
            why = "cannot write " + tmp.string();
            return false;
        }
    }
    fs::rename(tmp, folder / kManifestFile, ec);
    if (ec)
    {
        why = "cannot write " + (folder / kManifestFile).string() + ": " + ec.message();
        return false;
    }
    return true;
}

bool read_window_record(const fs::path &folder, WindowRecord &record, WindowRecordManifest &manifest, std::string &why)
{
    record = WindowRecord{};
    manifest = WindowRecordManifest{};
    std::ifstream min(folder / kManifestFile, std::ios::binary);
    if (!min)
    {
        why = (folder / kManifestFile).string() + " is missing: a partial record (the run did not finish writing it)";
        return false;
    }
    const nlohmann::json m = nlohmann::json::parse(min, nullptr, false);
    std::size_t rows = 0, first = 0, last = 0;
    std::string end;
    try
    {
        if (m.is_discarded() || m.value("schema", "") != "dMapper window record")
            throw std::runtime_error("not a window record manifest");
        read_run_of(m, manifest);
        record.n_windows = m.at("n_windows").get<std::size_t>();
        rows = m.at("rows").get<std::size_t>();
        first = m.at("first_window").get<std::size_t>();
        last = m.at("last_window").get<std::size_t>();
        end = m.at("end").get<std::string>();
        record.recording = recording_of(m);
    }
    catch (const std::exception &e)
    {
        why = (folder / kManifestFile).string() + ": " + e.what();
        return false;
    }
    if (manifest.schema_version < kWindowRecordOldestSchema || manifest.schema_version > kWindowRecordSchemaVersion)
    {
        why = "record schema " + std::to_string(manifest.schema_version) + ", this build reads " + std::to_string(kWindowRecordOldestSchema) +
              " to " + std::to_string(kWindowRecordSchemaVersion) + " (a record of another build: a run makes it again)";
        return false;
    }
    const std::optional<RecordEnd> known = record_end_of(end);
    if (!known)
    {
        why = "the manifest's end '" + end + "' is not known";
        return false;
    }
    record.end = *known;

    const std::vector<Column> cols = record_columns(manifest.schema_version);
    std::ifstream in(folder / kRowsFile, std::ios::binary);
    std::string line;
    if (!in || !std::getline(in, line))
    {
        why = "cannot read " + (folder / kRowsFile).string();
        return false;
    }
    if (!line.empty() && line.back() == '\r') // a header saved with CRLF (an editor) reads as the rows do
        line.pop_back();
    const std::vector<std::string> header = split(line);
    if (header.size() != cols.size())
    {
        why = (folder / kRowsFile).string() + ": " + std::to_string(header.size()) + " columns, schema " +
              std::to_string(manifest.schema_version) + " has " + std::to_string(cols.size());
        return false;
    }
    for (std::size_t k = 0; k < cols.size(); k++)
        if (header[k] != cols[k].name)
        {
            why = (folder / kRowsFile).string() + ": column " + std::to_string(k + 1) + " is '" + header[k] + "', not '" + cols[k].name + "'";
            return false;
        }
    std::size_t line_no = 1;
    while (std::getline(in, line))
    {
        line_no++;
        if (!line.empty() && line.back() == '\r')
            line.pop_back();
        if (line.empty())
            continue;
        const std::vector<std::string> cells = split(line);
        const auto bad = [&](const std::string &what)
        {
            why = (folder / kRowsFile).string() + " line " + std::to_string(line_no) + ": " + what;
            return false;
        };
        if (cells.size() != cols.size())
            return bad(std::to_string(cells.size()) + " cells, not " + std::to_string(cols.size()));
        WindowRecordRow row;
        std::size_t reading_cells = 0, reading_empty = 0;
        for (std::size_t k = 0; k < cols.size(); k++)
            if (cols[k].reading)
            {
                reading_cells++;
                reading_empty += cells[k].empty();
            }
        if (reading_empty != 0 && reading_empty != reading_cells)
            return bad("some readings are empty and some are not");
        if (reading_empty == 0)
            row.readings.emplace();
        // the verdict: there when its first column is filled; without it every verdict column is empty
        std::size_t verdict_filled = 0;
        bool verdict_there = false;
        for (std::size_t k = 0; k < cols.size(); k++)
            if (cols[k].verdict)
            {
                verdict_filled += !cells[k].empty();
                if (cols[k].name == kVerdictFlagColumn)
                    verdict_there = !cells[k].empty();
            }
        if (!verdict_there && verdict_filled != 0)
            return bad("a verdict reading without the verdict's flags");
        if (verdict_there)
            row.verdict.emplace();
        for (std::size_t k = 0; k < cols.size(); k++)
        {
            if ((cols[k].reading && !row.readings) || (cols[k].verdict && !row.verdict))
                continue;
            if (!cols[k].get(row, cells[k]))
                return bad("'" + cells[k] + "' is not a value of " + cols[k].name);
        }
        if (row.window != record.rows.size())
            return bad("window " + std::to_string(row.window + 1) + " where window " + std::to_string(record.rows.size() + 1) +
                       " belongs (a window doubled, missing or out of order)");
        if (row.verdict)
        {
            // the evidence's fields the row holds itself (lm_factor and the normalised moves are not kept)
            WindowEvidence &e = row.verdict->evidence;
            e.window = static_cast<int>(row.window) + 1;
            e.time_s = row.first_time_s - (record.rows.empty() ? row.first_time_s : record.rows.front().first_time_s);
            e.stop = row.stop;
            e.iterations = row.last_iteration + 1;
            e.rejected_steps = row.rejected_steps;
            e.steps_not_applied = row.steps_not_applied;
            e.big_jump_nodes = row.big_jump_nodes;
        }
        record.rows.push_back(std::move(row));
    }
    if (record.rows.size() != rows || (rows > 0 && (first != 1 || last != rows)) || rows > record.n_windows)
    {
        why = "the manifest names " + std::to_string(rows) + " rows (windows " + std::to_string(first) + " to " + std::to_string(last) +
              " of " + std::to_string(record.n_windows) + "), the file has " + std::to_string(record.rows.size());
        return false;
    }
    if (record.end == RecordEnd::complete && rows != record.n_windows)
    {
        why = "the manifest says complete, but holds " + std::to_string(rows) + " of " + std::to_string(record.n_windows) + " windows";
        return false;
    }

    // the node file: a magic word, the schema, the number of windows, then per window its number, its node count and its
    // poses; a file that ends early, holds more, or whose windows are doubled, missing or out of order is refused
    const std::string nodes_name = (folder / kNodesFile).string();
    std::ifstream nin(folder / kNodesFile, std::ios::binary);
    binary_io::Reader r(nin);
    char magic[sizeof(kNodesMagic)] = {};
    nin.read(magic, sizeof(magic));
    std::uint32_t schema = 0;
    std::uint64_t n_rows = 0;
    r.value(schema);
    r.value(n_rows);
    if (!nin || std::memcmp(magic, kNodesMagic, sizeof(magic)) != 0)
    {
        why = "cannot read " + nodes_name + " (missing, or not a record's node file)";
        return false;
    }
    if (schema != static_cast<std::uint32_t>(manifest.schema_version) || n_rows != record.rows.size())
    {
        why = nodes_name + ": schema " + std::to_string(schema) + " with " + std::to_string(n_rows) + " windows, the manifest says schema " +
              std::to_string(manifest.schema_version) + " with " + std::to_string(record.rows.size());
        return false;
    }
    for (WindowRecordRow &row : record.rows)
    {
        std::uint32_t w = 0, n = 0;
        r.value(w);
        r.value(n);
        if (!nin)
        {
            why = nodes_name + " ends before window " + std::to_string(row.window + 1);
            return false;
        }
        if (w != row.window + 1)
        {
            why = nodes_name + ": window " + std::to_string(w) + " where window " + std::to_string(row.window + 1) +
                  " belongs (doubled, missing or out of order)";
            return false;
        }
        if (n != row.nodes)
        {
            why = "window " + std::to_string(row.window + 1) + " has " + std::to_string(n) + " nodes in " + kNodesFile + ", its row says " +
                  std::to_string(row.nodes);
            return false;
        }
        row.poses.resize(n);
        for (Eigen::Affine3d &p : row.poses)
            read_pose(r, p);
        if (!nin)
        {
            why = nodes_name + " ends inside window " + std::to_string(row.window + 1);
            return false;
        }
    }
    if (nin.peek() != std::ifstream::traits_type::eof())
    {
        why = nodes_name + " holds more than the manifest's " + std::to_string(record.rows.size()) + " windows";
        return false;
    }
    return true;
}

bool find_window_record(const fs::path &path, fs::path &folder, std::string &why)
{
    std::error_code ec;
    if (fs::is_regular_file(path / kManifestFile, ec))
    {
        folder = path;
        return true;
    }
    // the record_* folders; those with their manifest first: a folder without it (a run that stopped before its end)
    // does not stand in the way of a complete record of a later run into the same folder (master review 2026-12-14)
    std::vector<fs::path> found, partial;
    if (fs::is_directory(path, ec))
        for (const auto &entry : fs::directory_iterator(path, ec))
            if (entry.is_directory() && entry.path().filename().string().rfind("record_", 0) == 0)
                (fs::is_regular_file(entry.path() / kManifestFile, ec) ? found : partial).push_back(entry.path());
    if (found.empty())
        found = partial; // one of them is refused by the reader as a partial record, naming why
    if (found.size() == 1)
    {
        folder = found[0];
        return true;
    }
    if (found.empty())
        why = "no record in " + path.string() + " (a run writes one with write_window_record = true)";
    else
    {
        why = "more than one record in " + path.string() + "; name one:";
        for (const fs::path &f : found)
            why += " " + f.filename().string();
    }
    return false;
}

fs::path reserve_record_folder(const fs::path &output)
{
    const std::time_t t = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
    std::tm tm{};
#ifdef _WIN32
    localtime_s(&tm, &t);
#else
    localtime_r(&t, &tm);
#endif
    char stamp[32];
    std::strftime(stamp, sizeof(stamp), "%Y-%m-%d_%H-%M-%S", &tm);
    std::error_code ec;
    fs::create_directories(output, ec);
    for (int n = 1;; n++)
    {
        const fs::path folder = output / (std::string("record_") + stamp + (n > 1 ? "_" + std::to_string(n) : std::string()));
        if (fs::create_directory(folder, ec)) // false if it exists: the next name
            return folder;
        if (ec || n > 1000)
            return folder;
    }
}

void FolderWindowRecordSink::reserve()
{
    if (folder_.empty())
        folder_ = reserve_record_folder(output_);
}

bool FolderWindowRecordSink::write(const WindowRecord &record, std::string &why)
{
    reserve();
    if (!write_window_record(folder_, record, config_, why))
        return false;
    why.clear();
    return true;
}
