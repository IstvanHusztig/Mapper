#include "place_export.h"

#include "saved_result_folder.h"

#include <Eigen/Geometry>
#include <laszip/laszip_api.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cwctype>
#include <stdexcept>
#include <system_error>

namespace fs = std::filesystem;

namespace
{
    struct ExportedPoints
    {
        std::vector<Eigen::Vector3d> positions;
        std::vector<unsigned short> intensities, passes;
        std::vector<double> times;
        void add(const SavedPoint &p, std::size_t pass)
        {
            positions.push_back(p.position.cast<double>());
            intensities.push_back(p.normalized);
            times.push_back(p.time_s);
            passes.push_back(static_cast<unsigned short>(std::min<std::size_t>(pass, 65535)));
        }
    };

    std::wstring lower(std::wstring text)
    {
        std::transform(text.begin(), text.end(), text.begin(), [](wchar_t c) { return static_cast<wchar_t>(std::towlower(c)); });
        return text;
    }

    bool uncompressed(const fs::path &file) { return lower(file.extension().wstring()) == L".las"; }

    // a point cloud only, and never over one a run wrote (Windows' names know no upper and lower case)
    void refuse_wrong_file(const PlaceExport &place)
    {
        if (!uncompressed(place.file) && lower(place.file.extension().wstring()) != L".laz")
            throw std::runtime_error("the file's name must end in .laz or .las");
        // in any folder: another result's cloud is as little to be lost as this one's (master review of bc66114a)
        if (lower(place.file.filename().wstring()).starts_with(L"scan_lio_"))
            throw std::runtime_error("a result's own clouds are named scan_lio_...: choose another name");
    }

    // LASzip's writer, closed and given back whatever happens
    class LasWriter
    {
    public:
        // (through the plain constructor, so that a throw here is cleaned up too)
        LasWriter(const ExportedPoints &points, const std::string &file, bool compress) : LasWriter()
        {
            laszip_header *header = nullptr;
            check(laszip_create(&writer_));
            check(laszip_get_header_pointer(writer_, &header));
            header->global_encoding = 1; // as the result's clouds
            header->version_major = 1;
            header->version_minor = 2;
            header->point_data_format = 1; // with the time
            header->point_data_record_length = 28;
            header->number_of_point_records = header->number_of_points_by_return[0] = static_cast<laszip_U32>(points.positions.size());
            header->x_scale_factor = header->y_scale_factor = header->z_scale_factor = 0.0001; // as the result's clouds
            Eigen::AlignedBox3d box;
            for (const Eigen::Vector3d &p : points.positions)
                box.extend(p);
            header->min_x = box.min().x(), header->min_y = box.min().y(), header->min_z = box.min().z();
            header->max_x = box.max().x(), header->max_y = box.max().y(), header->max_z = box.max().z();
            check(laszip_open_writer(writer_, file.c_str(), compress));
            open_ = true;
            check(laszip_get_point_pointer(writer_, &point_));
        }
        ~LasWriter()
        {
            if (open_)
                laszip_close_writer(writer_);
            if (writer_)
                laszip_destroy(writer_);
        }
        LasWriter(const LasWriter &) = delete;
        LasWriter &operator=(const LasWriter &) = delete;

        void write(const ExportedPoints &points, std::size_t i)
        {
            point_->intensity = points.intensities[i];
            point_->gps_time = points.times[i] * 1e9; // nanoseconds, as the result's clouds
            point_->point_source_ID = points.passes[i];
            check(laszip_set_coordinates(writer_, points.positions[i].data()));
            check(laszip_write_point(writer_));
        }
        void close()
        {
            open_ = false;
            check(laszip_close_writer(writer_));
        }

    private:
        LasWriter() = default;
        static void check(laszip_I32 failed)
        {
            if (failed)
                throw std::runtime_error("the points cannot be written to the temporary folder (disk full?)");
        }
        laszip_POINTER writer_ = nullptr;
        laszip_point *point_ = nullptr;
        bool open_ = false;
    };

    // removed when it goes out of scope, whatever happened
    struct TemporaryFile
    {
        fs::path path;
        ~TemporaryFile()
        {
            std::error_code ignored;
            fs::remove(path, ignored);
        }
    };

    // LASzip opens a file by its name in the system's code page, which has no ő for example: written under a plain name
    // in the temporary folder, copied beside the file, then put in its place
    void write_whole(const ExportedPoints &points, const fs::path &file, const std::atomic<bool> *cancel)
    {
        static std::atomic<unsigned> number{0};
        const std::string own = std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + "_" + std::to_string(number++);
        const bool compress = !uncompressed(file);
        const TemporaryFile plain{fs::temp_directory_path() / ("dmapper_export_" + own + (compress ? ".laz" : ".las"))};
        const TemporaryFile beside{file.parent_path() / ("dmapper_export_" + own + ".part")};
        {
            LasWriter writer(points, plain.path.string(), compress);
            for (std::size_t i = 0; i < points.positions.size(); i++)
            {
                if (i % 100000 == 0 && cancel && cancel->load())
                    throw std::runtime_error("cancelled");
                writer.write(points, i);
            }
            writer.close();
        }
        std::error_code ec;
        fs::copy_file(plain.path, beside.path, ec);
        if (!ec)
            fs::rename(beside.path, file, ec);
        if (ec)
            throw std::runtime_error("the file cannot be written: " + ec.message());
    }
}

fs::path export_file_for(const fs::path &typed, const std::vector<fs::path> &waiting)
{
    const auto awaited = [&](const fs::path &file) {
        const std::wstring name = lower(file.lexically_normal().wstring());
        return std::any_of(waiting.begin(), waiting.end(), [&](const fs::path &w) { return lower(w.lexically_normal().wstring()) == name; });
    };
    const std::wstring ending = lower(typed.extension().wstring());
    const bool complete = ending == L".laz" || ending == L".las";
    std::error_code ec;
    // there by now: the dialog asked and the answer was to replace it, also when an export still waiting goes there
    if (complete && (!awaited(typed) || fs::exists(typed, ec)))
        return typed;
    const fs::path extension = complete ? typed.extension() : fs::path(L".laz");
    const fs::path base = complete ? typed.parent_path() / typed.stem() : typed;
    fs::path file = base;
    file += extension;
    for (int n = 2; (fs::exists(file, ec) || awaited(file)) && n < 10000; n++)
    {
        file = base;
        file += L" (" + std::to_wstring(n) + L")";
        file += extension;
    }
    return file;
}

PlaceExported export_place(const PlaceExport &place, std::size_t most_points, const std::atomic<bool> *cancel,
                           const std::function<void(std::size_t done, std::size_t of)> &progress)
{
    refuse_wrong_file(place);
    const FullDensityReader reader(place.result_folder);
    // by chunk, so that a chunk two passes share is read once
    std::vector<std::size_t> chunks;
    for (const std::array<double, 2> &range : place.ranges)
        for (const std::size_t c : chunks_covering(reader.times(), range[0], range[1]))
            if (std::find(chunks.begin(), chunks.end(), c) == chunks.end())
                chunks.push_back(c);
    std::sort(chunks.begin(), chunks.end());

    PlaceExported done;
    ExportedPoints points;
    for (std::size_t k = 0; k < chunks.size(); k++)
    {
        progress(k, chunks.size());
        const std::vector<SavedPoint> chunk = reader.read(chunks[k], cancel);
        done.empty_chunks += chunk.empty() ? 1 : 0;
        for (std::size_t r = 0; r < place.ranges.size(); r++)
            for (const SavedPoint &p : section_points(chunk, place.ranges[r][0], place.ranges[r][1], place.ball))
                points.add(p, r + 1);
        if (points.positions.size() > most_points)
            throw std::runtime_error("more points than the free memory holds (" + std::to_string(most_points) + ")");
    }
    progress(chunks.size(), chunks.size());
    if (points.positions.empty())
        throw std::runtime_error("no recorded point there");
    write_whole(points, place.file, cancel);
    done.points = points.positions.size();
    return done;
}
