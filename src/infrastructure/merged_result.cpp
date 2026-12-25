#include "merged_result.h"

#include "dmapper_version.h"
#include "folder_result_sink.h"
#include "place_notes_file.h"
#include "result_layout.h"
#include "run_result_folder.h"
#include "saved_result_folder.h"
#include "toml_config_repository.h"
#include "window_record_file.h"

#include <laszip/laszip_api.h>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <numeric>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <utility>
#include <vector>

namespace fs = std::filesystem;

namespace
{
    void check_cancel(const std::atomic<bool> *cancel)
    {
        if (cancel && cancel->load())
            throw std::runtime_error("cancelled");
    }

    std::string named(const fs::path &file) { return file.parent_path().filename().string() + "/" + file.filename().string(); }

    struct Laszip
    {
        laszip_POINTER handle = nullptr;
        bool reading = false, writing = false;
        Laszip()
        {
            if (laszip_create(&handle))
                throw std::runtime_error("LASzip cannot be started");
        }
        ~Laszip()
        {
            if (reading)
                laszip_close_reader(handle);
            if (writing)
                laszip_close_writer(handle);
            laszip_destroy(handle);
        }
        Laszip(const Laszip &) = delete;
        Laszip &operator=(const Laszip &) = delete;
    };

    // a cloud written from other clouds' points, every field of theirs kept but the position and the time
    class CloudCopy
    {
    public:
        CloudCopy(fs::path file, const std::atomic<bool> *cancel) : file_(std::move(file)), cancel_(cancel) {}

        // move: null keeps the coordinates exactly as they are stored
        void add(const fs::path &from, const Eigen::Affine3d *move, double add_s)
        {
            Laszip in;
            laszip_BOOL compressed = 0;
            laszip_header *header = nullptr;
            laszip_point *point = nullptr;
            if (laszip_open_reader(in.handle, from.string().c_str(), &compressed))
                throw std::runtime_error(named(from) + " cannot be read");
            in.reading = true;
            if (laszip_get_header_pointer(in.handle, &header) || laszip_get_point_pointer(in.handle, &point))
                throw std::runtime_error(named(from) + " cannot be read");
            if (!out_.writing)
                open(*header);
            else if (header->point_data_record_length != record_bytes_)
                throw std::runtime_error(named(from) + " holds other fields than the first result's cloud");
            copy_points(in, *header, *point, from, move, add_s);
        }

        void close()
        {
            if (!out_.writing)
                return;
            out_.writing = false;
            if (laszip_close_writer(out_.handle))
                cannot_write();
        }

    private:
        void copy_points(Laszip &in, const laszip_header &header, laszip_point &point, const fs::path &from, const Eigen::Affine3d *move, double add_s)
        {
            const laszip_U64 count = header.extended_number_of_point_records ? header.extended_number_of_point_records : header.number_of_point_records;
            for (laszip_U64 i = 0; i < count; i++)
            {
                if ((i & 0xFFFF) == 0)
                    check_cancel(cancel_);
                if (laszip_read_point(in.handle))
                    throw std::runtime_error(named(from) + " ends after " + std::to_string(i) + " of " + std::to_string(count) + " points");
                point.gps_time += add_s * 1e9; // nanoseconds
                if (laszip_set_point(out_.handle, &point) || (move && !place(in, *move)) || laszip_write_point(out_.handle) || laszip_update_inventory(out_.handle))
                    cannot_write();
            }
        }
        // the point read last, moved, as the coordinates of the one to write
        bool place(Laszip &in, const Eigen::Affine3d &move)
        {
            laszip_F64 xyz[3];
            if (laszip_get_coordinates(in.handle, xyz))
                return false;
            const Eigen::Vector3d p = move * Eigen::Vector3d(xyz[0], xyz[1], xyz[2]);
            return !laszip_set_coordinates(out_.handle, p.data());
        }
        [[noreturn]] void cannot_write() const { throw std::runtime_error(named(file_) + " cannot be written (disk full?)"); }
        void open(const laszip_header &like)
        {
            if (laszip_set_header(out_.handle, &like) || laszip_open_writer(out_.handle, file_.string().c_str(), 1))
                throw std::runtime_error(named(file_) + " cannot be written");
            out_.writing = true;
            record_bytes_ = like.point_data_record_length;
        }
        fs::path file_;
        const std::atomic<bool> *cancel_;
        Laszip out_;
        unsigned record_bytes_ = 0;
    };

    // a chunk's trajectory with its first column, the time in nanoseconds, moved on; the rest of each line as it is
    void copy_trajectory(const fs::path &from, const fs::path &to, double add_s)
    {
        std::ifstream in(from);
        std::ofstream out(to);
        std::string line;
        if (!in || !std::getline(in, line))
            throw std::runtime_error(named(from) + " cannot be read");
        out << line << "\n";
        while (std::getline(in, line))
        {
            const std::size_t end = line.find(' ');
            if (end == std::string::npos)
                continue;
            out << std::setprecision(20) << std::stod(line.substr(0, end)) + add_s * 1e9 << line.substr(end) << "\n";
        }
        out.close();
        if (!out)
            throw std::runtime_error(named(to) + " cannot be written (disk full?)");
    }

    struct Source
    {
        fs::path folder;
        std::vector<ResultChunk> chunks;
        std::optional<WindowRecord> record;
        std::string settings_hash;
        fs::path chunk_cloud(std::size_t c) const { return folder / result_layout::chunk_cloud(c); }
        double first_s() const { return chunks.front().nodes.front().time_s; }
        double last_s() const { return chunks.back().nodes.back().time_s; }
    };

    Source read_source(const fs::path &folder, Logger &logger)
    {
        Source source;
        source.folder = folder;
        source.chunks = read_result_chunks(folder);
        for (const ResultChunk &c : source.chunks)
            if (c.nodes.empty())
                throw std::runtime_error(folder.filename().string() + ": a part of its trajectory is empty");
        fs::path record_folder;
        std::string why;
        WindowRecord record;
        WindowRecordManifest manifest;
        if (find_window_record(folder, record_folder, why) && read_window_record(record_folder, record, manifest, why))
        {
            source.record = std::move(record);
            source.settings_hash = manifest.settings_hash;
        }
        else
            log_warning(logger) << "merge: " << folder.filename().string() << " has no window record that can be read (" << why << "); its windows are not judged in the merged result";
        return source;
    }

    nlohmann::json numbers(const Eigen::Vector3d &v) { return {v.x(), v.y(), v.z()}; }

    nlohmann::json described(const Source &source)
    {
        nlohmann::json files = nlohmann::json::array();
        if (source.record)
            for (const RecordedFile &f : source.record->recording)
                files.push_back({{"role", f.role}, {"name", f.name}, {"bytes", f.bytes}, {"sha256", f.sha256}});
        return {{"result", source.folder.filename().string()}, {"chunks", source.chunks.size()}, {"settings_hash", source.settings_hash}, {"recording", files}};
    }

    void write_merge_file(const fs::path &file, const MergeRequest &request, const MergeShift &shift, const Source &first, const Source &second)
    {
        nlohmann::json pairs = nlohmann::json::array(), move = nlohmann::json::array();
        for (const cloud_merge::SpotPair &p : request.pairs)
            pairs.push_back({{"first", numbers(p.first)}, {"second", numbers(p.second)}});
        for (int r = 0; r < 3; r++)
            move.push_back({shift.move(r, 0), shift.move(r, 1), shift.move(r, 2), shift.move(r, 3)});
        const cloud_merge::MergeFit &fit = request.fit;
        nlohmann::json j = {{"schema", 1}, {"dmapper_version", dmapper_version()}, {"first", described(first)}, {"second", described(second)}, {"spots", pairs},
                            {"second_in_first", move}, {"second_time_added_s", shift.time_s}, {"second_windows_added", shift.windows},
                            {"fit", {{"share_at_start", fit.share_at_start}, {"share", fit.share}, {"moved_m", fit.moved_m}, {"turned_deg", fit.turned_deg},
                                     {"weakest_direction", numbers(fit.weakest_direction)}}}};
        if (std::isfinite(fit.median_distance_m))
            j["fit"]["median_distance_m"] = fit.median_distance_m;
        if (std::isfinite(fit.held_to_m)) // left out: the surfaces do not fix the place along the weakest direction
            j["fit"]["held_to_m"] = fit.held_to_m;
        std::ofstream out(file);
        out << j.dump(2) << "\n";
        out.close();
        if (!out)
            throw std::runtime_error(named(file) + " cannot be written (disk full?)");
    }

    // the folder while it is written: deleted unless it was kept
    class Unfinished
    {
    public:
        explicit Unfinished(const fs::path &out) : out_(out), now_(out.string() + "_running")
        {
            std::error_code ec;
            if (fs::exists(out_, ec) || fs::exists(now_, ec) || !fs::create_directories(now_, ec))
                throw std::runtime_error(out_.filename().string() + " cannot be made");
        }
        ~Unfinished()
        {
            std::error_code ignored;
            if (!kept_)
                fs::remove_all(now_, ignored);
        }
        const fs::path &folder() const { return now_; }
        // from here on under the result's own name
        void rename()
        {
            fs::rename(now_, out_);
            now_ = out_;
        }
        void keep() { kept_ = true; }

    private:
        fs::path out_, now_;
        bool kept_ = false;
    };

    // of one point as the file stores it: other fields, another length
    unsigned bytes_per_point(const fs::path &cloud)
    {
        Laszip in;
        laszip_BOOL compressed = 0;
        laszip_header *header = nullptr;
        if (laszip_open_reader(in.handle, cloud.string().c_str(), &compressed))
            throw std::runtime_error(named(cloud) + " cannot be read");
        in.reading = true;
        if (laszip_get_header_pointer(in.handle, &header))
            throw std::runtime_error(named(cloud) + " cannot be read");
        return header->point_data_record_length;
    }

    // whether the merged clouds of both can become one file; without it the chunks' clouds hold every point
    bool merged_clouds_join(const Source &first, const Source &second, Logger &logger)
    {
        const fs::path a = first.folder / result_layout::merged_cloud, b = second.folder / result_layout::merged_cloud;
        if (!fs::is_regular_file(a) || !fs::is_regular_file(b))
            return false;
        if (bytes_per_point(a) == bytes_per_point(b))
            return true;
        log_warning(logger) << "merge: saved without " << result_layout::merged_cloud
                            << ": the points of the two results have different fields (normalized reflectivity in one of them only); the chunks' clouds hold all points";
        return false;
    }

    // the clouds and trajectories of both, numbered through; the merged cloud where both have one
    void write_clouds(const Source &first, const Source &second, const MergeShift &shift, const fs::path &to, const std::atomic<bool> *cancel,
                      const std::function<void(std::size_t, std::size_t)> &progress, Logger &logger)
    {
        const std::size_t n = first.chunks.size() + second.chunks.size();
        const bool merged = merged_clouds_join(first, second, logger);
        const std::size_t steps = n + (merged ? 1 : 0);
        for (std::size_t c = 0; c < n; c++)
        {
            check_cancel(cancel);
            const bool of_first = c < first.chunks.size();
            const Source &source = of_first ? first : second;
            const std::size_t own = of_first ? c : c - first.chunks.size();
            const fs::path cloud = source.chunk_cloud(own), trajectory = source.folder / result_layout::chunk_trajectory(own);
            if (of_first)
                fs::copy_file(trajectory, to / result_layout::chunk_trajectory(c));
            else
                copy_trajectory(trajectory, to / result_layout::chunk_trajectory(c), shift.time_s);
            if (fs::is_regular_file(cloud) && of_first) // a missing cloud stays missing: the loader names it
                fs::copy_file(cloud, to / result_layout::chunk_cloud(c));
            else if (fs::is_regular_file(cloud))
            {
                CloudCopy copy(to / result_layout::chunk_cloud(c), cancel);
                copy.add(cloud, nullptr, shift.time_s);
                copy.close();
            }
            progress(c + 1, steps);
        }
        if (!merged)
            return;
        CloudCopy both(to / result_layout::merged_cloud, cancel);
        both.add(first.folder / result_layout::merged_cloud, nullptr, 0.0);
        both.add(second.folder / result_layout::merged_cloud, &shift.move, shift.time_s);
        both.close();
        progress(steps, steps);
    }

    void check_written(const FolderResultSink &sink)
    {
        if (const std::string file = sink.not_written(); !file.empty())
            throw std::runtime_error(named(file) + " cannot be written (disk full?)");
    }

    // the poses, in the format every result has
    void write_poses(const Source &first, const Source &second, const MergeShift &shift, const fs::path &to, Logger &logger)
    {
        std::vector<Eigen::Affine3d> poses;
        for (const ResultChunk &c : first.chunks)
            poses.push_back(c.pose);
        for (const ResultChunk &c : second.chunks)
            poses.push_back(shift.move * c.pose);
        TomlConfigRepository settings;
        FolderResultSink sink(to, settings, logger);
        sink.chunk_poses(poses);
        check_written(sink);
    }

    // the session file; it names the folder it is in, `to`
    void write_session(const Source &first, const Source &second, const fs::path &to, Logger &logger)
    {
        SessionSummary summary;
        summary.chunk_count = first.chunks.size() + second.chunks.size();
        for (const Source *s : {&first, &second})
            for (const ResultChunk &c : s->chunks)
                for (std::size_t k = 1; k < c.nodes.size(); k++)
                    summary.trajectory_length_m += (c.nodes[k].pose.translation() - c.nodes[k - 1].pose.translation()).norm();
        TomlConfigRepository settings;
        FolderResultSink sink(to, settings, logger);
        sink.session(summary);
        check_written(sink);
    }

    // the record of both, where both have one; the settings are the first one's
    void write_record(const Source &first, const Source &second, const MergeShift &shift, const fs::path &to, Logger &logger)
    {
        const std::optional<fs::path> params = newest_run_file(first.folder, "dMapper_params_", ".toml");
        OdometryConfig config;
        RunPaths paths;
        GuiPreferences gui;
        if (params)
        {
            fs::copy_file(*params, to / params->filename());
            TomlConfigRepository().load(params->string(), config, paths, gui);
        }
        if (!first.record || !second.record)
            return;
        if (first.settings_hash != second.settings_hash)
            log_warning(logger) << "merge: the two results were made with different odometry settings; the merged one names the first one's";
        std::string why;
        if (!write_window_record(reserve_record_folder(to), joined_record(*first.record, *second.record, shift), config, why))
            throw std::runtime_error("the window record cannot be written: " + why);
    }

    void write_notes(const MergeRequest &request, const MergeShift &shift, const fs::path &to)
    {
        PlaceNotesRead first = read_place_notes(request.first), second = read_place_notes(request.second);
        for (const PlaceNotesRead *read : {&first, &second})
            if (!read->error.empty())
                throw std::runtime_error("the marked places cannot be read: " + read->error);
        if (!first.notes && !second.notes)
            return;
        const PlaceNotes joined = joined_notes(first.notes.value_or(PlaceNotes{}), second.notes.value_or(PlaceNotes{}), shift);
        if (const std::string why = write_place_notes(to, joined); !why.empty())
            throw std::runtime_error("the marked places cannot be written: " + why);
    }

    std::size_t windows_of(const Source &source) { return source.record ? source.record->rows.size() : 0; }

    void shift_times(SpotAnalysis &analysis, double by_s)
    {
        for (std::array<double, 2> &pass : analysis.passes)
            pass = {pass[0] + by_s, pass[1] + by_s};
        for (PassColour &colour : analysis.pass_colours)
            colour.time_s += by_s;
    }
}

PlaceNotes joined_notes(const PlaceNotes &first, const PlaceNotes &second, const MergeShift &shift)
{
    PlaceNotes joined = first;
    const int windows = static_cast<int>(shift.windows);
    for (PlaceNote note : second.places)
    {
        note.first_window += windows;
        note.last_window += windows;
        for (std::optional<double> *time : {&note.time_s, &note.end_time_s})
            if (*time)
                **time += shift.time_s;
        if (note.analysis)
            shift_times(*note.analysis, shift.time_s);
        if (note.spot)
        {
            const Eigen::Vector3d p = shift.move * Eigen::Vector3d((*note.spot)[0], (*note.spot)[1], (*note.spot)[2]);
            note.spot = {p.x(), p.y(), p.z()};
        }
        note.id = note.added ? next_added_id(joined) : "P" + std::to_string(note.first_window) + "-" + std::to_string(note.last_window);
        joined.places.push_back(std::move(note));
    }
    return joined;
}

WindowRecord joined_record(const WindowRecord &first, const WindowRecord &second, const MergeShift &shift)
{
    WindowRecord joined = first;
    joined.end = RecordEnd::merged;
    for (WindowRecordRow row : second.rows)
    {
        row.window += shift.windows;
        row.first_time_s += shift.time_s;
        row.last_time_s += shift.time_s;
        for (Eigen::Affine3d &pose : row.poses)
            pose = shift.move * pose;
        joined.rows.push_back(std::move(row));
    }
    joined.n_windows = joined.rows.size();
    joined.recording.insert(joined.recording.end(), second.recording.begin(), second.recording.end());
    return joined;
}

void write_merged_result(const MergeRequest &request, const std::atomic<bool> *cancel, const std::function<void(std::size_t, std::size_t)> &progress, Logger &logger)
{
    const Source first = read_source(request.first, logger), second = read_source(request.second, logger);
    MergeShift shift;
    shift.move = request.fit.second_in_first;
    shift.time_s = first.last_s() + merge_gap_s - second.first_s();
    shift.windows = windows_of(first);
    Unfinished folder(request.out);
    write_clouds(first, second, shift, folder.folder(), cancel, progress, logger);
    write_poses(first, second, shift, folder.folder(), logger);
    write_record(first, second, shift, folder.folder(), logger);
    write_notes(request, shift, folder.folder());
    write_merge_file(folder.folder() / merge_file_name, request, shift, first, second);
    check_cancel(cancel);
    folder.rename();
    write_session(first, second, request.out, logger);
    folder.keep();
    log_info(logger) << "merge: " << request.second.filename().string() << " joined to " << request.first.filename().string() << ", saved as "
                     << request.out.filename().string() << ": " << first.chunks.size() << " + " << second.chunks.size() << " chunks, the second one's times "
                     << shift.time_s << " s later";
}

cloud_merge::Pieces read_merge_pieces(const fs::path &first, const fs::path &second, const cloud_merge::SpotPairs &pairs, const std::atomic<bool> *cancel,
                                      const std::function<void(std::size_t done, std::size_t of)> &progress)
{
    cloud_merge::Pieces pieces;
    const FullDensityReader first_reader(first), second_reader(second);
    const std::size_t all = first_reader.chunks() + second_reader.chunks();
    for (std::size_t c = 0; c < all; c++)
    {
        progress(c, all);
        const bool of_first = c < first_reader.chunks();
        std::vector<Eigen::Vector3d> points;
        for (const SavedPoint &p : of_first ? first_reader.read(c, cancel) : second_reader.read(c - first_reader.chunks(), cancel))
            points.push_back(p.position.cast<double>());
        cloud_merge::add_points(pieces, points, pairs, of_first ? cloud_merge::Cloud::First : cloud_merge::Cloud::Second);
    }
    progress(all, all);
    if (cancel && *cancel)
        throw std::runtime_error("cancelled");
    if (pieces.spots_first.empty() || pieces.spots_second.empty())
        throw std::runtime_error("there are no points around the spots of " + (pieces.spots_first.empty() ? first : second).filename().string());
    return pieces;
}

fs::path next_merged_result(const fs::path &first)
{
    std::error_code ec;
    for (int n = 0;; n++)
    {
        const fs::path out = first.parent_path() / ("merged_result_" + std::to_string(n));
        if (!fs::exists(out, ec) && !fs::exists(out.string() + "_running", ec))
            return out;
    }
}
