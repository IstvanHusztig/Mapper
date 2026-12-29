#pragma once

// RecordingSource adapter for a recording folder (infrastructure): LiDAR chunks (*.laz/*.las, LASzip)
// paired with IMU chunks (*.csv).

#include <functional>
#include <utility>
#include "input_ports.h"
#include "recording_files.h"
#include "recording_hashes.h"

#include <memory>
#include <mutex>
#include <string>
#include <vector>

class RecordingFolderSource : public RecordingSource
{
public:
    explicit RecordingFolderSource(RecordingFiles files) : files_(std::move(files)) {}

    bool open(Logger &logger) override;
    void set_checkpoint(std::function<void()> checkpoint) override { checkpoint_ = std::move(checkpoint); }
    std::size_t chunk_count() const override { return files_.pair_count(); }
    Imu read_imu(std::size_t chunk, const ImuCalibration &calibration, Logger &logger) override;
    std::vector<Point3Di> read_points(std::size_t chunk, const PointFilter &filter, Logger &logger) override;

    std::vector<RecordedFile> recorded_files() override { return hashes_ ? hashes_->wait() : std::vector<RecordedFile>{}; }
    std::vector<std::string> problems() override;

    const RecordingFiles &files() const { return files_; }

private:
    void keep_problem(std::string sentence); // for problems(); an empty one is none

    RecordingFiles files_;
    std::unique_ptr<RecordingHashes> hashes_; // from open on
    std::function<void()> checkpoint_;
    std::mutex problems_mutex_; // the chunks may be read on several threads
    std::vector<std::string> problems_;
};

//! This function load inertial measurement unit data.
//! This function expects a file with the following format:
//! timestamp angular_velocity_x angular_velocity_y angular_velocity_z linear_acceleration_x linear_acceleration_y linear_acceleration_z imu_id
//! @note imu_id is an optional column, if not present, it is assumed that all data comes from the same IMU.
//! @param imu_file - path to file with IMU data
//! @param imuToUse - id number of IMU to use, the same index as in pointcloud return by @ref load_point_cloud
//! @param calibration - gyro scale applied to the parsed values before they are stored (see ImuCalibration)
//! @param problem - set to a sentence for the user when lines could not be read (they are left out, the others are
//! returned), a column is missing or the file can't be read (a file with a header; the legacy format does not check);
//! untouched otherwise. Also logged
//! @return the samples ((timestamp, timestampUnix), angular_velocity, linear_acceleration)
Imu load_imu(const std::string &imu_file, int imuToUse, Logger &logger, const ImuCalibration &calibration = {},
             std::string *problem = nullptr);

//! This function load point cloud from LAS/LAZ file.
//! Each point is shifted by the LiDAR-IMU lever arm.
//! @param lazFile - path to file with point cloud
//! @param ommit_points_with_timestamp_equals_zero - if true, points with timestamp == 0 will be omited
//! @param filter_threshold_xy - threshold for filtering points in xy plane
//! @param lever_arm - LiDAR-IMU lever arm added to each point
//! @param checkpoint - called every 65536 points (a pause waits in it, a cancelled run throws from it); empty: none
//! @param broken_off - set to a sentence for the user when a point cannot be read (the file breaks off): the points before
//! it are returned; untouched otherwise. The sentence is logged as a warning in any case
//! @return vector of points of @ref Point3Di type
//! @throws std::runtime_error, naming the file, when it cannot be opened as a point cloud
std::vector<Point3Di> load_point_cloud(const std::string &lazFile, bool ommit_points_with_timestamp_equals_zero, double filter_threshold_xy_inner, double filter_threshold_xy_outer,
                                       const Eigen::Vector3d &lever_arm, Logger &logger, const std::function<void()> &checkpoint = {}, std::string *broken_off = nullptr);
