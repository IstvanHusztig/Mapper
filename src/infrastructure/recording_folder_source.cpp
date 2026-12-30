#include "recording_folder_source.h"

#include "csv.hpp"

#include <laszip/laszip_api.h>

#include <array>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <set>
#include <stdexcept>
#include <string_view>

namespace fs = std::filesystem;

bool RecordingFolderSource::open(Logger &logger)
{
    for (std::size_t i = 0; i < chunk_count(); i++)
        for (const std::string *name : {&files_.laz[i], &files_.csv[i]})
            if (!fs::exists(*name))
            {
                log_error(logger) << "File '" << *name << "' does not exist.";
                return false;
            }
    hashes_ = std::make_unique<RecordingHashes>(files_);
    return true;
}

Imu RecordingFolderSource::read_imu(std::size_t chunk, const ImuCalibration &calibration, Logger &logger)
{
    std::string damaged;
    Imu samples = load_imu(files_.csv[chunk], 0, logger, calibration, &damaged);
    keep_problem(std::move(damaged));
    return samples;
}

std::vector<Point3Di> RecordingFolderSource::read_points(std::size_t chunk, const PointFilter &filter, Logger &logger)
{
    std::string broken_off;
    std::vector<Point3Di> points = load_point_cloud(files_.laz[chunk], filter.omit_zero_timestamp, filter.xy_inner, filter.xy_outer, filter.lever_arm, logger,
                                                    checkpoint_, &broken_off);
    keep_problem(std::move(broken_off));
    return points;
}

void RecordingFolderSource::keep_problem(std::string sentence)
{
    if (sentence.empty())
        return;
    const std::lock_guard<std::mutex> lock(problems_mutex_);
    problems_.push_back(std::move(sentence));
}

std::vector<std::string> RecordingFolderSource::problems()
{
    const std::lock_guard<std::mutex> lock(problems_mutex_);
    return problems_;
}

namespace
{
// one line of an IMU file with a header, the gyro scaled as parsed; throws when a value is not a number
ImuSample imu_sample_of(csv::CSVRow &row, const ImuCalibration &calibration)
{
    const double timestamp = row["timestamp"].get<double>();
    const double timestampUnix = row["timestampUnix"].get<double>();
    Eigen::Vector3f gyr;
    gyr.x() = calibration.gyro(0, row["gyroX"].get<double>());
    gyr.y() = calibration.gyro(1, row["gyroY"].get<double>());
    gyr.z() = calibration.gyro(2, row["gyroZ"].get<double>());
    Eigen::Vector3f acc;
    acc.x() = row["accX"].get<double>();
    acc.y() = row["accY"].get<double>();
    acc.z() = row["accZ"].get<double>();
    return {std::pair(timestamp / 1e9, timestampUnix / 1e9), gyr, acc};
}

// the lines of an IMU file that could not be read (a value that is not a number, too few or too many values)
struct DamagedLines
{
    std::size_t lines = 0; // all read, the header not counted
    std::size_t damaged = 0, first = 0, last = 0;

    void add()
    {
        damaged++;
        last = lines;
        if (first == 0)
            first = lines;
    }

    // for the user; empty without one. Line 1 of the file is its header; empty lines are not counted
    std::string sentence(const std::string &file) const
    {
        if (damaged == 0)
            return {};
        std::string s = "The IMU file '" + fs::path(file).filename().string() + "' is damaged: " + std::to_string(damaged) + " of its " +
                        std::to_string(lines) + " lines could not be read and " + (damaged == 1 ? "was" : "were") + " left out (" +
                        (damaged == 1 ? "line " : "the first is line ") + std::to_string(first + 1) + ").";
        if (last == lines)
            s += " Its last line is one of them: the file may end too early.";
        return s;
    }
};

// A row the parser makes of an empty line: it takes a line's end in two (CR and LF) as one line only when both lie in the
// same of its parts of 10 MB
bool is_empty_line(csv::CSVRow &row)
{
    return row.size() == 1 && row[std::size_t{0}].get<csv::string_view>().empty();
}

// a damaged line is left out and counted, the lines after it are read
void read_imu_rows(csv::CSVReader &reader, std::size_t columns, bool has_imu_id, int imuToUse, const ImuCalibration &calibration, Imu &samples,
                   DamagedLines &damaged)
{
    for (csv::CSVRow &row : reader)
    {
        if (is_empty_line(row))
            continue;
        damaged.lines++;
        if (row.size() != columns)
        {
            damaged.add();
            continue;
        }
        try
        {
            const int imu_id = has_imu_id ? row["imuId"].get<int>() : -1;
            if (imu_id < 0 || imuToUse == imu_id)
                samples.push_back(imu_sample_of(row, calibration));
        }
        catch (const std::runtime_error &)
        {
            damaged.add();
        }
    }
}

// the format without a header: gyro, acceleration and the optional id and unix time behind the time stamp
void read_legacy_imu(const std::string &imu_file, int imuToUse, const ImuCalibration &calibration, Imu &all_data)
{
    std::ifstream myfile(imu_file);
    if (myfile.is_open())
    {
        while (myfile)
        {
            double data[7];
            double timestampUnix = 0.0;
            int imuId = 0;
            std::string line;
            std::getline(myfile, line);
            std::istringstream iss(line);
            iss >> data[0] >> data[1] >> data[2] >> data[3] >> data[4] >> data[5] >> data[6];
            if (!iss.eof())
            {
                iss >> imuId;
            }
            if (!iss.eof())
            {
                iss >> timestampUnix;
            }
            if (data[0] > 0 && imuId == imuToUse)
            {
                Eigen::Vector3f gyr;
                gyr.x() = calibration.gyro(0, data[1]);
                gyr.y() = calibration.gyro(1, data[2]);
                gyr.z() = calibration.gyro(2, data[3]);

                Eigen::Vector3f acc;
                acc.x() = data[4];
                acc.y() = data[5];
                acc.z() = data[6];

                all_data.push_back({std::pair(data[0] / 1e9, timestampUnix / 1e9), gyr, acc});
            }
        }
        myfile.close();
    }
}
} // namespace

Imu load_imu(const std::string &imu_file, int imuToUse, Logger &logger, const ImuCalibration &calibration, std::string *problem)
{
    Imu all_data;
    const auto tell = [&](LogLevel level, const std::string &sentence)
    {
        logger.write(level, sentence);
        if (problem)
            *problem = sentence;
    };

    csv::CSVFormat format;
    format.delimiter({' ', ',', '\t'});
    format.variable_columns(csv::VariableColumnPolicy::KEEP); // a line of another length is counted, not dropped without a word
    format.quote(false); // the files have no quotes; a damaged character read as one would swallow the lines after it

    try
    {
        csv::CSVReader reader(imu_file, format);

        const auto columns = reader.get_col_names();
        const std::set<std::string> columnsSet(columns.begin(), columns.end());

        // mandatory columns
        const bool hasTsColumn = columnsSet.contains("timestamp");
        const bool hasGyrosColumns = columnsSet.contains("gyroX") && columnsSet.contains("gyroY") && columnsSet.contains("gyroZ");
        const bool hasAccsColumns = columnsSet.contains("accX") && columnsSet.contains("accY") && columnsSet.contains("accZ");

        // optional
        const bool hasImuIdColumn = columnsSet.contains("imuId");
        const bool hasUnixTimestampColumn = columnsSet.contains("timestampUnix");

        // check if legacy
        bool is_legacy = true;
        if (hasTsColumn)
        {
            is_legacy = false;
            if (!hasAccsColumns || !hasGyrosColumns || !hasUnixTimestampColumn)
            {
                tell(LogLevel::Error, "The IMU file '" + fs::path(imu_file).filename().string() + "' lacks one of the columns it needs: " +
                                          "timestamp,timestampUnix,gyroX,gyroY,gyroZ,accX,accY,accZ");
                return all_data;
            }
        }

        if (!is_legacy)
        {
            DamagedLines damaged;
            read_imu_rows(reader, columns.size(), hasImuIdColumn, imuToUse, calibration, all_data, damaged);
            const std::string sentence = damaged.sentence(imu_file);
            if (!sentence.empty())
                tell(LogLevel::Warning, sentence);
        }
        if (is_legacy)
        {
            read_legacy_imu(imu_file, imuToUse, calibration, all_data);
        }
    }
    catch (const std::exception &e)
    {
        tell(LogLevel::Error, "The IMU file '" + fs::path(imu_file).filename().string() + "' could not be read to its end (" + e.what() + ").");
    }

    return all_data;
}

namespace
{
// true if a LAS or LAZ file ends before its points start: LASzip aborts the whole program on such a file instead of
// reporting an error. What is no LAS file at all is left to LASzip, which refuses it.
bool ends_before_its_points(const std::string &file)
{
    std::array<char, 105> header{}; // the public header's first bytes, up to the point format
    std::ifstream in(file, std::ios::binary);
    if (!in.read(header.data(), header.size()) || std::string_view(header.data(), 4) != "LASF")
        return false;
    std::uint32_t points_start = 0;
    std::memcpy(&points_start, header.data() + 96, sizeof(points_start));
    const bool compressed = (header[104] & 0x80) != 0; // compressed points begin with the 8 bytes that say where their chunk table is
    std::error_code ec;
    const std::uintmax_t size = fs::file_size(file, ec);
    return !ec && size < std::uintmax_t{points_start} + (compressed ? 8 : 0);
}

// a LASzip reader on one file: closed and freed at its end, also when the reading ends by an exception
class LazReader
{
public:
    explicit LazReader(const std::string &file) : name_(fs::path(file).filename().string())
    {
        if (ends_before_its_points(file))
            throw std::runtime_error("The point cloud file '" + name_ + "' cannot be opened: it is damaged, it ends before its first point.");
        if (laszip_create(&reader_))
            throw std::runtime_error("The point cloud file '" + name_ + "' cannot be read: LASzip does not start.");
        laszip_BOOL is_compressed = 0;
        opened_ = !laszip_open_reader(reader_, file.c_str(), &is_compressed);
        if (!opened_ || laszip_get_header_pointer(reader_, &header_) || laszip_get_point_pointer(reader_, &point_))
        {
            const std::string why = "The point cloud file '" + name_ + "' cannot be opened: it is damaged, or another program holds it (" + cause() + ").";
            release();
            throw std::runtime_error(why);
        }
    }
    ~LazReader() { release(); }
    LazReader(const LazReader &) = delete;
    LazReader &operator=(const LazReader &) = delete;

    const std::string &name() const { return name_; }
    const laszip_header &header() const { return *header_; }
    const laszip_point &point() const { return *point_; }
    bool read_next() { return !laszip_read_point(reader_); }

private:
    std::string cause() const
    {
        laszip_CHAR *text = nullptr;
        return laszip_get_error(reader_, &text) || !text ? std::string("no cause given") : std::string(text);
    }
    void release()
    {
        if (opened_)
            laszip_close_reader(reader_);
        laszip_destroy(reader_);
    }

    std::string name_;
    laszip_POINTER reader_ = nullptr;
    laszip_header *header_ = nullptr;
    laszip_point *point_ = nullptr;
    bool opened_ = false;
};
} // namespace

std::vector<Point3Di> load_point_cloud(const std::string &lazFile, bool ommit_points_with_timestamp_equals_zero, double filter_threshold_xy_inner, double filter_threshold_xy_outer,
                                       const Eigen::Vector3d &lever_arm, Logger &logger, const std::function<void()> &checkpoint, std::string *broken_off)
{
    std::vector<Point3Di> points;
    LazReader reader(lazFile);
    const laszip_header *header = &reader.header();
    const laszip_point *point = &reader.point();

    int counter_ts0 = 0;
    int counter_filtered_points = 0;

    for (laszip_U32 j = 0; j < header->number_of_point_records; j++)
    {
        if (checkpoint && j % 65536 == 0)
            checkpoint();

        if (!reader.read_next())
        {
            const std::string why = "The point cloud file '" + reader.name() + "' breaks off: " + std::to_string(j) + " of its " +
                                    std::to_string(header->number_of_point_records) + " points could be read, and only they are processed.";
            log_warning(logger) << why;
            if (broken_off)
                *broken_off = why;
            break;
        }

        Point3Di p;
        p.index_pose = 0;  // set when the points are cut into windows
        p.index_point = 0; // read by nothing; before 2026-12-13 left uninitialized, so the cache and the captures held
                           // whatever the stack held (a record's known answer saw it differ between loads)
        int id = point->user_data;

        // shift by the LiDAR-IMU lever arm from the settings (the IMU position in the point frame, in the NWU output axes:
        // X front, Y left, Z up)
        Eigen::Affine3d calibration = Eigen::Affine3d::Identity();
        calibration.translation() = lever_arm;

        const Eigen::Vector3d pf(
            header->x_offset + header->x_scale_factor * static_cast<double>(point->X),
            header->y_offset + header->y_scale_factor * static_cast<double>(point->Y),
            header->z_offset + header->z_scale_factor * static_cast<double>(point->Z));

        p.point = calibration * (pf);
        p.lidarid = id;
        p.timestamp = point->gps_time;
        p.intensity = point->intensity;

        if (p.timestamp == 0 && ommit_points_with_timestamp_equals_zero)
        {
            counter_ts0++;
        }
        else
        {
            if (sqrt(pf.x() * pf.x() + pf.y() * pf.y()) > filter_threshold_xy_inner && sqrt(pf.x() * pf.x() + pf.y() * pf.y()) < filter_threshold_xy_outer)
            {
                points.emplace_back(p);
            }
            else
            {
                counter_filtered_points++;
            }
        }
    }

    {
        auto msg = log_info(logger);
        msg << header->number_of_point_records << " - " << counter_filtered_points << " = " << points.size();
        if (counter_ts0 > 0)
            msg << " (points with 0 timestamp: " << counter_ts0 << ")";
    }

    return points;
}
