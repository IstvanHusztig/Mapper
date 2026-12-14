#include "saved_result_folder.h"

#include "run_result_folder.h"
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

    // the points of one chunk file, placed by the chunk's pose, into `thin`; the chunk's first and last point time
    void read_chunk_cloud(const fs::path &file, const Eigen::Affine3d &pose, VoxelThinning &thin, SavedResult &result,
                          const std::atomic<bool> *cancel, double &first_s, double &last_s)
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
            result.points_read++;
            thin.add(p, result.cloud);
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
    result.cloud_voxel_m = options.voxel_m;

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

    // the clouds: each chunk's file placed by its pose; a missing file is named with the time its nodes cover
    VoxelThinning thin(options.voxel_m, options.max_points);
    for (std::size_t c = 0; c < chunks.size(); c++)
    {
        const ResultChunk &chunk = chunks[c];
        const fs::path file = folder / ("scan_lio_" + std::to_string(c) + ".laz");
        const double nodes_first = chunk.nodes.empty() ? 0.0 : chunk.nodes.front().time_s;
        const double nodes_last = chunk.nodes.empty() ? 0.0 : chunk.nodes.back().time_s;
        const double t0 = result.trajectory.front().time_s;
        if (!fs::is_regular_file(file))
        {
            result.coverage.push_back(file.filename().string() + " is missing: no points from " + seconds(nodes_first - t0) + " s to " +
                                      seconds(nodes_last - t0) + " s");
            continue;
        }
        if (thin.capped())
        {
            result.coverage.push_back(file.filename().string() + " not shown: the overview's " + std::to_string(options.max_points) +
                                      " points were reached");
            continue;
        }
        double first_s = 0.0, last_s = 0.0;
        read_chunk_cloud(file, chunk.pose, thin, result, cancel, first_s, last_s);
        if (first_s <= last_s && !chunk.nodes.empty() && !cloud_times_fit(first_s, last_s, nodes_first, nodes_last))
            throw std::runtime_error(file.string() + ": its points' times (" + seconds(first_s) + " to " + seconds(last_s) +
                                     " s) are not on its trajectory's clock (" + seconds(nodes_first) + " to " + seconds(nodes_last) +
                                     " s): other time units, or a file of another result");
    }
    result.cloud_capped = thin.capped();
    log_info(logger) << "result view: " << result.name << ": " << result.trajectory.size() << " nodes, " << result.windows.size()
                     << " windows" << (result.record_note.empty() ? std::string() : " (" + result.record_note + ")") << ", " << result.points_read
                     << " points read, " << result.cloud.size() << " shown at " << options.voxel_m << " m" << (result.cloud_capped ? " (capped)" : "");
    return result;
}
