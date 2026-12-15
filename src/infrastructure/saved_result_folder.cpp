#include "saved_result_folder.h"

#include "overview_thinning.h"
#include "run_result_folder.h"
#include "tbb_executor.h"
#include "toml_config_repository.h"
#include "window_record_file.h"

#include <laszip/laszip_api.h>

#include <algorithm>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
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

    // the points of one chunk file, placed by the chunk's pose, into `thin`; the chunk's first and last point time
    void read_chunk_cloud(const fs::path &file, const Eigen::Affine3d &pose, VoxelThinning &thin, ChunkCloud &out,
                          const std::atomic<bool> *cancel)
    {
        double &first_s = out.first_s;
        double &last_s = out.last_s;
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
            p.reflectivity = static_cast<float>(point->intensity);
            p.time_s = point->gps_time * 1e-9; // the saved clouds hold nanoseconds (folder_result_sink, laz_export)
            first_s = std::min(first_s, p.time_s);
            last_s = std::max(last_s, p.time_s);
            out.read++;
            thin.add(p, out.points);
        }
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

SavedResult read_saved_result(const fs::path &folder, const SavedResultOptions &options, const std::atomic<bool> *cancel, Logger &logger)
{
    SavedResult result;
    result.name = folder.filename().string();

    // the trajectory: required
    const std::vector<ResultChunk> chunks = read_result_chunks(folder);
    result.trajectory = place_chunks(chunks);
    if (result.trajectory.empty())
        throw std::runtime_error(folder.string() + ": the saved trajectory has no node");

    // the record: its windows, verdicts and readings
    {
        fs::path record_folder;
        std::string why;
        WindowRecord record;
        WindowRecordManifest manifest;
        if (!find_window_record(folder, record_folder, why))
            result.record_note = why;
        else if (!read_window_record(record_folder, record, manifest, why))
            result.record_note = record_folder.filename().string() + ": " + why;
        else
            for (const WindowRecordRow &row : record.rows)
                result.windows.push_back(SavedWindow{static_cast<int>(row.window) + 1, row.first_time_s, row.last_time_s, row.verdict, row.readings});
    }

    // the run's settings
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
        if (!params.empty())
        {
            RunPaths paths;
            GuiPreferences gui;
            TomlConfigRepository repository;
            result.settings_read = repository.load(params.back().string(), result.settings, paths, gui);
        }
    }

    // the clouds: each chunk's file placed by its pose and thinned on a thread of its own; then the chunks in order on
    // one grid (the same points as one pass in order), and over the cap the whole walk on a coarser grid; a missing
    // file is named with the time its nodes cover
    std::vector<ChunkCloud> clouds(chunks.size());
    const auto file_of = [&](std::size_t c) { return folder / ("scan_lio_" + std::to_string(c) + ".laz"); };
    TbbExecutor parallel;
    parallel.for_each_index(chunks.size(), [&](std::size_t c) {
        const fs::path file = file_of(c);
        if (!fs::is_regular_file(file))
        {
            clouds[c].missing = true;
            return;
        }
        VoxelThinning thin(options.finest_m, std::numeric_limits<std::size_t>::max());
        read_chunk_cloud(file, chunks[c].pose, thin, clouds[c], cancel);
    });
    VoxelThinning thin(options.finest_m, std::numeric_limits<std::size_t>::max());
    std::vector<SavedPoint> fine;
    for (std::size_t c = 0; c < chunks.size(); c++)
    {
        if (cancel && cancel->load())
            throw std::runtime_error("reading the result was cancelled");
        const ResultChunk &chunk = chunks[c];
        const fs::path file = file_of(c);
        const double nodes_first = chunk.nodes.empty() ? 0.0 : chunk.nodes.front().time_s;
        const double nodes_last = chunk.nodes.empty() ? 0.0 : chunk.nodes.back().time_s;
        const double t0 = result.trajectory.front().time_s;
        ChunkCloud &cloud = clouds[c];
        if (cloud.missing)
        {
            result.coverage.push_back(file.filename().string() + " is missing: no points from " + seconds(nodes_first - t0) + " s to " +
                                      seconds(nodes_last - t0) + " s");
            continue;
        }
        if (cloud.first_s <= cloud.last_s && !chunk.nodes.empty() && !cloud_times_fit(cloud.first_s, cloud.last_s, nodes_first, nodes_last))
            throw std::runtime_error(file.string() + ": its points' times (" + seconds(cloud.first_s) + " to " + seconds(cloud.last_s) +
                                     " s) are not on its trajectory's clock (" + seconds(nodes_first) + " to " + seconds(nodes_last) +
                                     " s): other time units, or a file of another result");
        result.points_read += cloud.read;
        for (const SavedPoint &p : cloud.points)
            thin.add(p, fine);
        std::vector<SavedPoint>().swap(cloud.points);
    }

    // the overview by shape
    OverviewThinned thinned = thin_by_shape(fine, OverviewGrids{options.finest_m, options.coarsest_m}, options.max_points, parallel, cancel);
    const std::size_t fine_points = fine.size();
    std::vector<SavedPoint>().swap(fine);
    result.cloud = std::move(thinned.points);
    result.cloud_grids_m = thinned.grids_m;
    result.cells_by_kind = thinned.cells;
    result.points_by_kind = thinned.kept;
    result.cloud_capped = thinned.raised;
    result.overview_shape = describe_overview(thinned);
    log_info(logger) << "result view: overview by shape: " << result.overview_shape;
    std::ostringstream grids;
    for (int k = 0; k < 3; k++)
        grids << (k ? ", " : "") << cell_kind_name(static_cast<CellKind>(k)) << " " << result.cloud_grids_m[k] << " m ("
              << result.cells_by_kind[k] << " cells, " << result.points_by_kind[k] << " points)";
    if (result.cloud_capped)
        result.coverage.push_back("the overview is coarser than asked (finest " + std::to_string(options.finest_m) + " m, coarsest " +
                                  std::to_string(options.coarsest_m) + " m), over the whole walk, to stay within " +
                                  std::to_string(options.max_points) + " points: " + grids.str());
    log_info(logger) << "result view: " << result.name << ": " << result.trajectory.size() << " nodes, " << result.windows.size()
                     << " windows" << (result.record_note.empty() ? std::string() : " (" + result.record_note + ")") << ", " << result.points_read
                     << " points read, " << fine_points << " on the finest grid, " << result.cloud.size() << " shown: " << grids.str()
                     << (result.cloud_capped ? " (coarser than asked: over the cap)" : "");
    return result;
}
