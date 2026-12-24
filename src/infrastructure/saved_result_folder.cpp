#include "saved_result_folder.h"

#include "cloud_cubes.h"
#include "laz_export.h"
#include "memory_budget.h"
#include "overview_file.h"
#include "overview_thinning.h"
#include "place_notes_file.h"
#include "run_result_folder.h"
#include "tbb_executor.h"
#include "toml_config_repository.h"
#include "window_record_file.h"

#include <laszip/laszip_api.h>

#include <algorithm>
#include <chrono>
#include <optional>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace fs = std::filesystem;

namespace
{
    struct LazReader
    {
        laszip_POINTER reader = nullptr;
        bool open = false;
        ~LazReader()
        {
            if (open)
                laszip_close_reader(reader);
            if (reader)
                laszip_destroy(reader);
        }
    };

    // one chunk file's points, thinned on their own
    struct ChunkCloud
    {
        bool missing = false;
        std::vector<SavedPoint> points; // one per voxel, the first in the file's order
        std::size_t read = 0;
        double first_s = 0.0, last_s = 0.0;
    };

    // the points of one chunk file, placed by the chunk's pose, each handed to `add` in the file's order; the chunk's
    // first and last point time and the points read
    template <class Add>
    void read_chunk_points(const fs::path &file, const Eigen::Affine3d &pose, double &first_s, double &last_s, std::size_t &read,
                           const std::atomic<bool> *cancel, Add add)
    {
        LazReader r;
        laszip_BOOL compressed = 0;
        if (laszip_create(&r.reader) || laszip_open_reader(r.reader, file.string().c_str(), &compressed))
            throw std::runtime_error(file.string() + ": cannot be opened as a LAZ file");
        r.open = true;
        laszip_header *header = nullptr;
        laszip_point *point = nullptr;
        if (laszip_get_header_pointer(r.reader, &header) || laszip_get_point_pointer(r.reader, &point))
            throw std::runtime_error(file.string() + ": cannot be read");
        const laszip_U64 count = header->extended_number_of_point_records ? header->extended_number_of_point_records
                                                                          : header->number_of_point_records;
        const bool recorded_too = has_raw_intensity(*header) && point->num_extra_bytes >= 2;
        first_s = std::numeric_limits<double>::infinity();
        last_s = -std::numeric_limits<double>::infinity();
        for (laszip_U64 i = 0; i < count; i++)
        {
            if ((i & 0xFFFF) == 0 && cancel && cancel->load())
                throw std::runtime_error("reading the result was cancelled");
            laszip_F64 xyz[3];
            if (laszip_read_point(r.reader) || laszip_get_coordinates(r.reader, xyz))
                throw std::runtime_error(file.string() + ": ends after " + std::to_string(i) + " of " + std::to_string(count) + " points");
            SavedPoint p;
            p.position = (pose * Eigen::Vector3d(xyz[0], xyz[1], xyz[2])).cast<float>();
            p.normalized = point->intensity;
            p.reflectivity = recorded_too ? raw_intensity_of(*point) : point->intensity;
            p.time_s = point->gps_time * 1e-9; // the saved clouds hold nanoseconds (folder_result_sink, laz_export)
            first_s = std::min(first_s, p.time_s);
            last_s = std::max(last_s, p.time_s);
            read++;
            add(p);
        }
    }

    // the points of one chunk file into `thin`
    void read_chunk_cloud(const fs::path &file, const Eigen::Affine3d &pose, VoxelThinning &thin, ChunkCloud &out,
                          const std::atomic<bool> *cancel)
    {
        read_chunk_points(file, pose, out.first_s, out.last_s, out.read, cancel, [&](const SavedPoint &p) { thin.add(p, out.points); });
    }

    std::string seconds(double v)
    {
        std::ostringstream s;
        s.setf(std::ios::fixed);
        s.precision(1);
        s << v;
        return s.str();
    }
}

const char *progress_step_words(int step)
{
    switch (step)
    {
    case SavedResultProgress::Trajectory:
        return "reading the trajectory and the record";
    case SavedResultProgress::SavedOverview:
        return "reading the saved overview";
    case SavedResultProgress::ChunkClouds:
        return "reading the chunk clouds";
    case SavedResultProgress::Shape:
        return "thinning the overview by shape";
    case SavedResultProgress::Saving:
        return "saving the overview for the next opening";
    case SavedResultProgress::Levels:
        return "sorting the overview into coarser levels";
    default:
        return "done";
    }
}

namespace
{
    void step(SavedResultProgress *progress, SavedResultProgress::Step s)
    {
        if (progress)
            progress->set(s);
    }

    // the text with the result's folder named without the folders above it: a message is shown with the result and goes
    // into the places' report, which is passed on (per-term-probes 10.7)
    std::string from_result_folder(std::string text, fs::path folder)
    {
        if (!folder.has_filename()) // written with a separator at its end
            folder = folder.parent_path();
        const std::string whole = folder.string(), name = folder.filename().string();
        if (whole.empty())
            return text;
        for (std::size_t at = text.find(whole); at != std::string::npos; at = text.find(whole, at + name.size()))
            text.replace(at, whole.size(), name);
        return text;
    }

    // the record: its windows, verdicts and readings; without one, why
    void read_record(const fs::path &folder, SavedResult &result)
    {
        fs::path record_folder;
        std::string why;
        WindowRecord record;
        WindowRecordManifest manifest;
        if (!find_window_record(folder, record_folder, why))
            result.record_note = from_result_folder(why, folder);
        else if (!read_window_record(record_folder, record, manifest, why))
            result.record_note = record_folder.filename().string() + ": " + from_result_folder(why, folder);
        else
            for (const WindowRecordRow &row : record.rows)
                result.windows.push_back(SavedWindow{static_cast<int>(row.window) + 1, row.first_time_s, row.last_time_s, row.verdict, row.readings,
                                                     row.poses.empty() ? std::nullopt : std::optional<Eigen::Vector3d>(row.poses.back().translation())});
    }

    // the run's settings: the last dMapper_params_*.toml
    void read_run_settings(const fs::path &folder, SavedResult &result)
    {
        std::vector<fs::path> params;
        std::error_code ec;
        for (const fs::directory_entry &e : fs::directory_iterator(folder, ec))
        {
            const std::string name = e.path().filename().string();
            if (e.is_regular_file() && name.rfind("dMapper_params_", 0) == 0 && e.path().extension() == ".toml")
                params.push_back(e.path());
        }
        std::sort(params.begin(), params.end());
        if (params.empty())
            return;
        RunPaths paths;
        GuiPreferences gui;
        TomlConfigRepository repository;
        result.settings_read = repository.load(params.back().string(), result.settings, paths, gui);
    }

    // the places to check as the user left them (per-term-probes 10.3b); a file that can't be used is named and left as
    // it is, the found places shown
    void read_notes(const fs::path &folder, SavedResult &result, Logger &logger)
    {
        PlaceNotesRead read = read_place_notes(folder);
        result.place_notes = std::move(read.notes);
        result.place_notes_note = read.error;
        result.place_notes_stamp = read.stamp;
        if (!read.error.empty())
            log_warning(logger) << "result view: " << read.error << "; the found places are shown";
    }

    fs::path chunk_file(const fs::path &folder, std::size_t c)
    {
        return folder / ("scan_lio_" + std::to_string(c) + ".laz");
    }

    OverviewSource source_of(const fs::path &file)
    {
        OverviewSource s;
        s.file = file.filename().string();
        std::error_code ec;
        const auto bytes = fs::file_size(file, ec);
        if (!ec)
        {
            s.bytes = static_cast<std::int64_t>(bytes);
            s.modified = static_cast<std::int64_t>(fs::last_write_time(file, ec).time_since_epoch().count());
        }
        return s;
    }

    // what the saved overview was built with: the values, each chunk cloud, and the chunks' poses that place its points
    // (master review of 9f5c0945: a result whose poses alone were rewritten would otherwise show the old placement)
    OverviewKey overview_key(const fs::path &folder, std::size_t chunks, const SavedResultOptions &options)
    {
        OverviewKey key;
        key.rule_version = overview_rule_version;
        key.finest_m = options.finest_m;
        key.coarsest_m = options.coarsest_m;
        key.max_points = options.max_points;
        key.rule = overview_rule_values();
        for (std::size_t c = 0; c < chunks; c++)
            key.sources.push_back(source_of(chunk_file(folder, c)));
        key.sources.push_back(source_of(folder / "session_poses.mrp"));
        return key;
    }

    struct OverviewInputs
    {
        const fs::path &folder;
        const std::vector<ResultChunk> &chunks;
        double t0 = 0.0; // the trajectory's first time
        const SavedResultOptions &options;
        const std::atomic<bool> *cancel = nullptr;
        SavedResultProgress *progress = nullptr;
    };

    // each chunk's file placed by its pose and thinned on a thread of its own
    std::vector<ChunkCloud> read_chunk_clouds(const OverviewInputs &in, TbbExecutor &parallel)
    {
        std::vector<ChunkCloud> clouds(in.chunks.size());
        parallel.for_each_index(in.chunks.size(), [&](std::size_t c) {
            const fs::path file = chunk_file(in.folder, c);
            if (!fs::is_regular_file(file))
                clouds[c].missing = true; // counted as done (master review of d9b8cb4c)
            else
            {
                VoxelThinning thin(in.options.finest_m, std::numeric_limits<std::size_t>::max());
                read_chunk_cloud(file, in.chunks[c].pose, thin, clouds[c], in.cancel);
            }
            if (in.progress)
            {
                in.progress->chunks_done++;
                if (in.progress->changed)
                    in.progress->changed();
            }
        });
        return clouds;
    }

    // the chunks in order on one grid (the same points as one pass in order); a missing chunk named with the time it
    // leaves without points, points off the trajectory's clock refused
    std::vector<SavedPoint> join_chunk_clouds(const OverviewInputs &in, std::vector<ChunkCloud> &clouds, SavedOverview &built)
    {
        std::vector<SavedPoint> fine;
        // its set of voxels is freed before the shape pass (master review: it outweighs the cloud itself)
        VoxelThinning thin(in.options.finest_m, std::numeric_limits<std::size_t>::max());
        for (std::size_t c = 0; c < in.chunks.size(); c++)
        {
            if (in.cancel && in.cancel->load())
                throw std::runtime_error("reading the result was cancelled");
            const ResultChunk &chunk = in.chunks[c];
            const fs::path file = chunk_file(in.folder, c);
            const double nodes_first = chunk.nodes.empty() ? 0.0 : chunk.nodes.front().time_s;
            const double nodes_last = chunk.nodes.empty() ? 0.0 : chunk.nodes.back().time_s;
            ChunkCloud &cloud = clouds[c];
            if (cloud.missing)
            {
                built.coverage.push_back(file.filename().string() + " is missing: no points from " + seconds(nodes_first - in.t0) + " s to " +
                                         seconds(nodes_last - in.t0) + " s");
                continue;
            }
            if (cloud.first_s <= cloud.last_s && !chunk.nodes.empty() && !cloud_times_fit(cloud.first_s, cloud.last_s, nodes_first, nodes_last))
                throw std::runtime_error(file.string() + ": its points' times (" + seconds(cloud.first_s) + " to " + seconds(cloud.last_s) +
                                         " s) are not on its trajectory's clock (" + seconds(nodes_first) + " to " + seconds(nodes_last) +
                                         " s): other time units, or a file of another result");
            built.points_read += cloud.read;
            for (const SavedPoint &p : cloud.points)
                thin.add(p, fine);
            std::vector<SavedPoint>().swap(cloud.points);
        }
        return fine;
    }

    std::string grids_text(const std::array<double, 3> &grids_m, const std::array<std::size_t, 3> &cells, const std::array<std::size_t, 3> &kept)
    {
        std::ostringstream grids;
        for (int k = 0; k < 3; k++)
            grids << (k ? ", " : "") << cell_kind_name(static_cast<CellKind>(k)) << " " << grids_m[k] << " m (" << cells[k] << " cells, " << kept[k]
                  << " points)";
        return grids.str();
    }

    // the overview by shape, from the points on the finest grid
    void shape_overview(std::vector<SavedPoint> &fine, const OverviewInputs &in, TbbExecutor &parallel, SavedOverview &built)
    {
        const SavedResultOptions &options = in.options;
        OverviewThinned thinned = thin_by_shape(fine, OverviewGrids{options.finest_m, options.coarsest_m}, options.max_points, parallel, in.cancel);
        built.fine_points = fine.size();
        std::vector<SavedPoint>().swap(fine);
        built.cloud = std::move(thinned.points);
        built.grids_m = thinned.grids_m;
        built.cells = thinned.cells;
        built.kept = thinned.kept;
        built.capped = thinned.raised;
        built.shape = describe_overview(thinned);
        if (built.capped)
            built.coverage.push_back("the overview is coarser than asked (finest " + std::to_string(options.finest_m) + " m, coarsest " +
                                     std::to_string(options.coarsest_m) + " m), over the whole walk, to stay within " +
                                     std::to_string(options.max_points) + " points: " + grids_text(built.grids_m, built.cells, built.kept));
    }

    SavedOverview build_overview(const OverviewInputs &in, TbbExecutor &parallel)
    {
        SavedOverview built;
        step(in.progress, SavedResultProgress::ChunkClouds);
        std::vector<SavedPoint> fine;
        {
            std::vector<ChunkCloud> clouds = read_chunk_clouds(in, parallel);
            fine = join_chunk_clouds(in, clouds, built);
        }
        step(in.progress, SavedResultProgress::Shape);
        shape_overview(fine, in, parallel, built);
        return built;
    }

    // saved for the next opening; the note says whether it was
    void save_overview(const fs::path &file, const OverviewKey &key, const SavedOverview &built, SavedResult &result, Logger &logger)
    {
        std::string why_not;
        if (write_overview_file(file, key, built, why_not))
            result.overview_note += " and saved in " + file.string();
        else
        {
            result.overview_note += ", not saved (" + why_not + ")";
            log_warning(logger) << "result view: the overview is not saved: " << why_not;
        }
    }

    // the points that lie together next to each other (design D37): the view cuts them into cubes chunk by chunk. An
    // overview saved in this order is left as it is.
    void order_by_cube(std::vector<SavedPoint> &cloud)
    {
        std::vector<std::pair<std::uint64_t, std::uint32_t>> at(cloud.size());
        for (std::size_t i = 0; i < cloud.size(); i++)
            at[i] = {cloud_cube_key(cloud[i].position), static_cast<std::uint32_t>(i)};
        if (std::is_sorted(at.begin(), at.end()))
            return;
        std::sort(at.begin(), at.end());
        std::vector<SavedPoint> ordered;
        ordered.reserve(cloud.size());
        for (const auto &[key, i] : at)
            ordered.push_back(cloud[i]);
        cloud.swap(ordered);
    }

    // the overview saved in the result when it was built with these values from these files; otherwise built and saved
    SavedOverview overview_of(const OverviewInputs &in, SavedResult &result, Logger &logger)
    {
        const OverviewKey key = overview_key(in.folder, in.chunks.size(), in.options);
        const fs::path saved_file = overview_file_path(in.folder);
        std::string why_built = "the saved overview not used (asked)";
        if (in.progress)
            in.progress->chunks = in.chunks.size();
        std::optional<SavedOverview> overview;
        if (in.options.keep_overview)
        {
            step(in.progress, SavedResultProgress::SavedOverview);
            overview = read_overview_file(saved_file, key, why_built);
        }
        result.overview_reused = overview.has_value();
        if (overview)
            return std::move(*overview);
        TbbExecutor parallel;
        SavedOverview built = build_overview(in, parallel);
        order_by_cube(built.cloud);
        result.overview_note = why_built + ": built";
        if (in.options.keep_overview)
        {
            step(in.progress, SavedResultProgress::Saving);
            save_overview(saved_file, key, built, result, logger);
        }
        return built;
    }

    // the overview into the result, with its coarser levels
    double take_overview(SavedOverview &overview, const SavedResultOptions &options, SavedResult &result, const std::atomic<bool> *cancel)
    {
        if (cancel && cancel->load())
            throw std::runtime_error("reading the result was cancelled");
        result.cloud = std::move(overview.cloud);
        order_by_cube(result.cloud);
        result.normalized_reflectivity = std::any_of(result.cloud.begin(), result.cloud.end(), [](const SavedPoint &p) { return p.normalized != p.reflectivity; });
        result.cloud_finest_m = options.finest_m;
        const auto levels_start = std::chrono::steady_clock::now();
        result.cloud_levels = coarser_levels(result.cloud, options.finest_m, cancel);
        const double levels_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - levels_start).count();
        result.points_read = overview.points_read;
        result.cloud_grids_m = overview.grids_m;
        result.cells_by_kind = overview.cells;
        result.points_by_kind = overview.kept;
        result.cloud_capped = overview.capped;
        result.overview_shape = overview.shape;
        result.coverage.insert(result.coverage.end(), overview.coverage.begin(), overview.coverage.end());
        return levels_s;
    }
}

SavedResult read_saved_result(const fs::path &folder, const SavedResultOptions &options, const std::atomic<bool> *cancel, Logger &logger,
                              SavedResultProgress *progress)
{
    step(progress, SavedResultProgress::Trajectory);
    SavedResult result;
    result.name = folder.filename().string();
    // the trajectory: required
    const std::vector<ResultChunk> chunks = read_result_chunks(folder);
    result.trajectory = place_chunks(chunks);
    if (result.trajectory.empty())
        throw std::runtime_error(folder.string() + ": the saved trajectory has no node");
    read_record(folder, result);
    read_run_settings(folder, result);
    read_notes(folder, result, logger);

    SavedResultOptions sized = options;
    if (sized.max_points == 0)
    {
        sized.max_points = overview_points_for_memory(free_memory_bytes());
        log_info(logger) << "result view: the overview keeps at most " << sized.max_points << " points (a quarter of the free memory)";
    }
    SavedOverview overview = overview_of(OverviewInputs{folder, chunks, result.trajectory.front().time_s, sized, cancel, progress}, result, logger);
    step(progress, SavedResultProgress::Levels);
    const double levels_s = take_overview(overview, sized, result, cancel);
    log_info(logger) << "result view: overview by shape: " << result.overview_shape;
    log_info(logger) << "result view: " << result.name << ": " << result.trajectory.size() << " nodes, " << result.windows.size() << " windows"
                     << (result.record_note.empty() ? std::string() : " (" + result.record_note + ")") << ", "
                     << (result.overview_reused ? "the saved overview read, " : result.overview_note + ", ") << result.points_read << " points read, "
                     << overview.fine_points << " on the finest grid, " << result.cloud.size()
                     << " shown: " << grids_text(result.cloud_grids_m, result.cells_by_kind, result.points_by_kind)
                     << (result.cloud_capped ? " (coarser than asked: over the cap)" : "") << "; its coarser levels in " << levels_s << " s";
    step(progress, SavedResultProgress::Done);
    return result;
}

FullDensityReader::FullDensityReader(const fs::path &folder) : folder_(folder)
{
    const std::vector<ResultChunk> chunks = read_result_chunks(folder);
    for (const ResultChunk &c : chunks)
    {
        poses_.push_back(c.pose);
        times_.push_back(c.nodes.empty() ? ChunkTimes{} : ChunkTimes{c.nodes.front().time_s, c.nodes.back().time_s});
    }
}

std::vector<SavedPoint> FullDensityReader::read(std::size_t chunk, const std::atomic<bool> *cancel) const
{
    std::vector<SavedPoint> points;
    const fs::path file = folder_ / ("scan_lio_" + std::to_string(chunk) + ".laz");
    if (chunk >= poses_.size() || !fs::is_regular_file(file))
        return points;
    double first_s = 0.0, last_s = 0.0;
    std::size_t read = 0;
    read_chunk_points(file, poses_[chunk], first_s, last_s, read, cancel, [&](const SavedPoint &p) { points.push_back(p); });
    return points;
}
