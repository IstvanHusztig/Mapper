#include "recording_folder_source.h"

#include "csv.hpp"

#include <laszip/laszip_api.h>

#include <filesystem>
#include <set>
#include <stdexcept>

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
    return load_imu(files_.csv[chunk].c_str(), 0, logger, calibration);
}

std::vector<Point3Di> RecordingFolderSource::read_points(std::size_t chunk, const PointFilter &filter, Logger &logger)
{
    std::string broken_off;
    std::vector<Point3Di> points = load_point_cloud(files_.laz[chunk], filter.omit_zero_timestamp, filter.xy_inner, filter.xy_outer, filter.lever_arm, logger,
                                                    checkpoint_, &broken_off);
    if (!broken_off.empty())
    {
        const std::lock_guard<std::mutex> lock(problems_mutex_);
        problems_.push_back(std::move(broken_off));
    }
    return points;
}

std::vector<std::string> RecordingFolderSource::problems()
{
    const std::lock_guard<std::mutex> lock(problems_mutex_);
    return problems_;
}

Imu load_imu(const std::string &imu_file, int imuToUse, Logger &logger, const ImuCalibration &calibration)
{
    Imu all_data;

    csv::CSVFormat format;
    format.delimiter({' ', ',', '\t'});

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
            if (!hasAccsColumns && !hasGyrosColumns && !hasUnixTimestampColumn)
            {
                log_error(logger) << "Input csv file is missing one of the mandatory columns :\n"
                                  << "timestamp,timestampUnix,gyroX,gyroY,gyroZ,accX,accY,accZ";
                return all_data;
            }
        }

        if (!is_legacy)
        {
            // check if all needed columns are in csv
            for (auto row : reader)
            {
                int imu_id = -1;
                if (hasImuIdColumn)
                {
                    imu_id = row["imuId"].get<int>();
                }
                if (imu_id < 0 || imuToUse == imu_id)
                {
                    double timestamp = row["timestamp"].get<double>();
                    double timestampUnix = row["timestampUnix"].get<double>();
                    Eigen::Vector3f gyr;
                    gyr.x() = calibration.gyro(0, row["gyroX"].get<double>());
                    gyr.y() = calibration.gyro(1, row["gyroY"].get<double>());
                    gyr.z() = calibration.gyro(2, row["gyroZ"].get<double>());
                    Eigen::Vector3f acc;
                    acc.x() = row["accX"].get<double>();
                    acc.y() = row["accY"].get<double>();
                    acc.z() = row["accZ"].get<double>();
                    all_data.push_back({std::pair(timestamp / 1e9, timestampUnix / 1e9), gyr, acc});
                }
            }
        }
        if (is_legacy)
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
    }
    catch (...)
    {
        log_info(logger) << "load_imu error for file: '" << imu_file << "'";
    }

    return all_data;
}

namespace
{
// a LASzip reader on one file: closed and freed at its end, also when the reading ends by an exception
class LazReader
{
public:
    explicit LazReader(const std::string &file) : name_(fs::path(file).filename().string())
    {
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
