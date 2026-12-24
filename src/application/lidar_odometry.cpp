#include "lidar_odometry.h"
#include <point_placement.h>
#include <functional>
#include <iomanip>
#include <sstream>
#include <fstream>
#include "ndt_map.h"
#include "odometry_state.h"
#include <transformations.h>
#include "consistency.h"
#include <mutex>
#include <optional>
#include "reflectivity.h"
#include <chrono>
#include <memory>

namespace fs = std::filesystem;

const float RAD_TO_DEG = 180.0f / M_PI;

bool load_data(RecordingSource& recording,
    PreviewSink& preview,
    const OdometryConfig &params,
    std::vector<std::vector<Point3Di>>& pointsPerFile,
    Imu& imu_data,
    bool debugMsg,
    ParallelExecutor& parallel,
    Logger& logger)
{
    log_info(logger) << "Loading data..\n--------------\n";

    // --- Load IMU data
    log_info(logger) << "loading IMU data from 'imu****.csv' ..\n";

    std::size_t minSize = recording.chunk_count();
    // Each thread loads into its own local vector
    std::vector<Imu> imuChunks(minSize);

    ImuCalibration calibration;
    calibration.gyro_scale = Eigen::Vector3d(params.gyro_scale_x, params.gyro_scale_y, params.gyro_scale_z);
    if (!calibration.is_identity())
        log_info(logger) << "gyro scale x/y/z " << std::setprecision(9) << calibration.gyro_scale.x() << " " << calibration.gyro_scale.y()
                         << " " << calibration.gyro_scale.z() << " (applied to the IMU values as read)";

    parallel.for_each_index(minSize, [&](size_t i)
        {
            imuChunks[i] = recording.read_imu(i, calibration, logger);
        });

    // Merge all chunks sequentially at the end
    for (auto& chunk : imuChunks)
        imu_data.insert(imu_data.end(), std::make_move_iterator(chunk.begin()), std::make_move_iterator(chunk.end()));

    // Sort once after merging
    std::sort(imu_data.begin(), imu_data.end(),
        [](const auto& a, const auto& b) {
            return a.timestamps.first < b.timestamps.first;
        });

    log_info(logger) << "Loading point clouds (" << minSize << " files)..\n";
    log_info(logger) << "total   - filter = kept\n-----------------------\n";

    pointsPerFile.resize(minSize);

    PointFilter filter;
    filter.omit_zero_timestamp = true;
    filter.xy_inner = params.filter_threshold_xy_inner;
    filter.xy_outer = params.filter_threshold_xy_outer;
    filter.lever_arm = get_lidar_imu_lever_arm(params);

    // --- Parallel load of LAZ files
    parallel.for_each_index(minSize, [&](size_t i)
        {
            auto data = recording.read_points(i, filter, logger);

            std::sort(data.begin(), data.end(), [](const Point3Di& a, const Point3Di& b)
                { return a.timestamp < b.timestamp; });

            // Optional calibration validation (first file only)
            if ((i == 0) && params.save_calibration_validation)
                preview.calibration_validation(data, (size_t)params.calibration_validation_points, logger);

            // Store results
            pointsPerFile[i] = std::move(data);
        });

    // --- Summary
    size_t totalPoints = 0;
    for (const auto& pp : pointsPerFile)
        totalPoints += pp.size();

    log_info(logger) << "TOTAL: " << totalPoints << "\n..loading finished.\n\n";
    return true;
}

namespace
{
    // roll, pitch, yaw [deg] of an orientation, as Fusion's FusionQuaternionToEuler computes them (float)
    Eigen::Vector3f roll_pitch_yaw_deg(const Eigen::Quaternionf& q)
    {
        const float to_deg = 180.0f / (float)M_PI;
        const float half_minus_qy_squared = 0.5f - q.y() * q.y();
        const float sin_pitch = 2.0f * (q.w() * q.y() - q.z() * q.x());
        const float pitch = sin_pitch <= -1.0f ? (float)M_PI / -2.0f : (sin_pitch >= 1.0f ? (float)M_PI / 2.0f : asinf(sin_pitch));
        return { atan2f(q.w() * q.x() + q.y() * q.z(), half_minus_qy_squared - q.x() * q.x()) * to_deg, pitch * to_deg,
                 atan2f(q.w() * q.z() + q.x() * q.y(), half_minus_qy_squared - q.z() * q.z()) * to_deg };
    }
}

void calculate_trajectory(
    ImuTrajectory& trajectory, Imu& imu_data, bool fusionConventionNwu, bool fusionConventionEnu, bool fusionConventionNed, double ahrs_gain, bool debugMsg, bool use_remove_imu_bias_from_first_stationary_scan,
    int startup_gyro_bias_nr_samples, double startup_gyro_bias_max_variance_deg2_s2, OrientationEstimator& ahrs, Logger& logger)
{
    // the first convention set, else north-west-up (the filter's default)
    AxesConvention convention = AxesConvention::Nwu;
    if (fusionConventionNwu)
        convention = AxesConvention::Nwu;
    else if (fusionConventionEnu)
        convention = AxesConvention::Enu;
    else if (fusionConventionNed)
        convention = AxesConvention::Ned;
    ahrs.reset(convention, ahrs_gain);
    int counter = 1;

    bool first = true;
    double last_ts = 0.0;

    log_info(logger) << "start calculating trajectory..";

    double bias_gyr_x = 0.0;
    double bias_gyr_y = 0.0;
    double bias_gyr_z = 0.0;

    if (use_remove_imu_bias_from_first_stationary_scan)
    {
        const size_t n = static_cast<size_t>(std::max(startup_gyro_bias_nr_samples, 0));
        if (n > 0 && imu_data.size() > n)
        {
            std::vector<double> gyr_x;
            std::vector<double> gyr_y;
            std::vector<double> gyr_z;

            for (size_t i = 0; i < n; i++)
            {
                const auto& [timestamp_pair, gyr, acc] = imu_data[i];

                gyr_x.push_back(gyr.x() * RAD_TO_DEG);
                gyr_y.push_back(gyr.y() * RAD_TO_DEG);
                gyr_z.push_back(gyr.z() * RAD_TO_DEG);
            }

            double mean_x = 0, mean_y = 0, mean_z = 0;
            for (size_t i = 0; i < n; i++)
            {
                mean_x += gyr_x[i];
                mean_y += gyr_y[i];
                mean_z += gyr_z[i];
            }
            mean_x /= static_cast<double>(n);
            mean_y /= static_cast<double>(n);
            mean_z /= static_cast<double>(n);

            double var_x = 0, var_y = 0, var_z = 0;
            for (size_t i = 0; i < n; i++)
            {
                var_x += (gyr_x[i] - mean_x) * (gyr_x[i] - mean_x);
                var_y += (gyr_y[i] - mean_y) * (gyr_y[i] - mean_y);
                var_z += (gyr_z[i] - mean_z) * (gyr_z[i] - mean_z);
            }
            double total_variance = (var_x + var_y + var_z) / static_cast<double>(n);

            if (total_variance > startup_gyro_bias_max_variance_deg2_s2)
            {
                log_warning(logger) << "start-up gyro bias: movement in the first " << n << " IMU samples (variance "
                                    << total_variance << " deg^2/s^2 > " << startup_gyro_bias_max_variance_deg2_s2
                                    << "), bias set to 0";
                bias_gyr_x = 0.0;
                bias_gyr_y = 0.0;
                bias_gyr_z = 0.0;
            }
            else
            {
                std::nth_element(gyr_x.begin(), gyr_x.begin() + n / 2, gyr_x.end());
                std::nth_element(gyr_y.begin(), gyr_y.begin() + n / 2, gyr_y.end());
                std::nth_element(gyr_z.begin(), gyr_z.begin() + n / 2, gyr_z.end());
                bias_gyr_x = gyr_x[n / 2];
                bias_gyr_y = gyr_y[n / 2];
                bias_gyr_z = gyr_z[n / 2];
            }
        }
        else
            log_warning(logger) << "start-up gyro bias: " << imu_data.size() << " IMU samples, startup_gyro_bias_nr_samples = "
                                << startup_gyro_bias_nr_samples << ", bias set to 0";

        log_info(logger) << "------------------";
        log_info(logger) << "GYRO BIAS";
        log_info(logger) << "bias_gyr_x [deg/s]: " << bias_gyr_x;
        log_info(logger) << "bias_gyr_y [deg/s]: " << bias_gyr_y;
        log_info(logger) << "bias_gyr_z [deg/s]: " << bias_gyr_z;
        log_info(logger) << "------------------";
    }

    for (const auto& [timestamp_pair, gyr, acc] : imu_data)
    {
        // the bias is a double, so each difference is a double, narrowed to float for the filter
        const Eigen::Vector3f gyroscope(static_cast<float>(static_cast<float>(gyr.x() * RAD_TO_DEG) - bias_gyr_x),
                                        static_cast<float>(static_cast<float>(gyr.y() * RAD_TO_DEG) - bias_gyr_y),
                                        static_cast<float>(static_cast<float>(gyr.z() * RAD_TO_DEG) - bias_gyr_z));
        // The gain stays at ahrs_gain throughout. A switch to 0 while |a| was outside 0.9-1.1 g used to be here; it never
        // took effect until the Fusion adapter fix (e41bd08), and once effective it made Livox 3's map worse (loop closure
        // corrected up to 1.48 m instead of 0.33 m, 2026-11-16), so it was removed.
        const Eigen::Vector3f accelerometer(acc.x(), acc.y(), acc.z());

        if (first)
        {
            ahrs.update(gyroscope, accelerometer, 1.0 / 200.0);
            first = false;
        }
        else
        {
            double curr_ts = timestamp_pair.first;
            double ts_diff = curr_ts - last_ts;

            // Safety catch for catastrophic cancellation jitter
            if (ts_diff <= 0.0)
                ts_diff = 0.002;

            ahrs.update(gyroscope, accelerometer, ts_diff);
        }

        last_ts = timestamp_pair.first;

        const Eigen::Quaternionf quat = ahrs.orientation();

        Eigen::Quaterniond d{ quat.w(), quat.x(), quat.y(), quat.z() };
        Eigen::Affine3d t{ Eigen::Matrix4d::Identity() };
        t.rotate(d);

        trajectory[timestamp_pair.first] = std::pair(t.matrix(), timestamp_pair.second);

        if (debugMsg)
        {
            const Eigen::Vector3f euler = roll_pitch_yaw_deg(quat);
            counter++;
            if (counter % 100 == 0)
            {
                log_debug(logger) << std::fixed << std::setprecision(1) << "Roll " << euler.x() << ", Pitch " << euler.y() << ", Yaw " << euler.z()
                                  << " [" << counter++ << " of " << (int)imu_data.size() << "]";
            }
        }
    }
}

namespace
{
    // A window that cannot be written would be read later as missing, or as what an earlier run left under its name, so
    // the run ends with it.
    bool save_window_points(PointStore &point_store, std::size_t window, const std::vector<Point3Di> &original,
                            const std::vector<Point3Di> &intermediate, Logger &logger)
    {
        if (point_store.save(PointSet::WindowOriginal, window, original) && point_store.save(PointSet::WindowIntermediate, window, intermediate))
            return true;
        log_error(logger) << "the points of window " << window + 1 << " cannot be written to " << point_store.location() << " (is the disk full?)";
        return false;
    }

// The recording's first points, for the first map (state.initial_points); returns the time they end at, 0 when the
// recording has no more than those.
double take_initial_points(const std::vector<std::vector<Point3Di>> &pointsPerFile, const OdometryConfig &params, OdometryState &state)
{
    int number_of_initial_points = 0;
    double timestamp_begin = 0.0;

    // Step 1: Pre-reserve to avoid vector reallocations
    state.initial_points.reserve(params.threshold_initial_points);

    for (const auto& pp : pointsPerFile)
    {
        for (const auto& p : pp)
        {
            number_of_initial_points++;
            state.initial_points.push_back(p);
            if (number_of_initial_points > params.threshold_initial_points)
            {
                timestamp_begin = p.timestamp;
                break;
            }
        }
        if (number_of_initial_points > params.threshold_initial_points)
            break;
    }
    return timestamp_begin;
}
}

bool compute_step_1(
    std::vector<std::vector<Point3Di>>& pointsPerFile, const OdometryConfig &params, OdometryState& state, ImuTrajectory& trajectory, std::vector<Window>& windows, PointStore& point_store, Logger& logger, ProgressReporter& progress, const Imu* imu_data)
{
    int dropped_windows = 0; // windows with too few points, reported at the end
    const double timestamp_begin = take_initial_points(pointsPerFile, params, state);

    std::vector<std::pair<double, double>> timestamps;
    std::vector<Eigen::Affine3d> poses;
    timestamps.reserve(trajectory.size());
    poses.reserve(trajectory.size());

    for (const auto& [time, pose_pair] : trajectory)
    {
        if (time < timestamp_begin)
            continue;

        timestamps.emplace_back(time, pose_pair.second);
        poses.emplace_back(pose_pair.first);
    }

    timestamps.shrink_to_fit();
    poses.shrink_to_fit();

    log_info(logger) << "number of poses: " << poses.size();

    if (poses.empty())
    {
        log_error(logger) << "Loading poses went wrong! Could not load poses!";
        return false;
    }

    // raw accelerometer of each trajectory node (the trajectory has one node per IMU sample, keyed by its timestamp)
    std::vector<Eigen::Vector3d> accelerations;
    if (imu_data && !imu_data->empty())
    {
        accelerations.reserve(timestamps.size());
        size_t j = 0;
        for (const auto& ts : timestamps)
        {
            while (j + 1 < imu_data->size() && (*imu_data)[j].timestamps.first < ts.first)
                j++;
            const Eigen::Vector3f& a = (*imu_data)[j].acc;
            accelerations.emplace_back(a.x(), a.y(), a.z());
        }
    }

    int threshold = params.threshold_nr_poses;

    const int n_iter = poses.size() / threshold;
    // index of the last node of the last window kept: the next window starts after the IMU's motion since then
    std::optional<size_t> previous_last_idx;
    windows.clear();
    windows.reserve(n_iter);

    for (size_t i = 0; i < n_iter; i++)
    {
        if (i % 50 == 0)
            progress.progress(i + 1, n_iter);

        Window& wd = windows.emplace_back();  // construct in-place
        wd.poses.reserve(threshold);
        wd.motion_model_poses.reserve(threshold);
        wd.timestamps.reserve(threshold);
        wd.imu_angles.reserve(threshold);

        const size_t start_idx = i * threshold;
        const size_t end_idx = (i + 1) * threshold;
        if (previous_last_idx)
            wd.imu_motion_from_previous = poses[*previous_last_idx].inverse() * poses[start_idx];

        for (size_t idx = start_idx; idx < end_idx; idx++)
        {
            wd.poses.emplace_back(poses[idx]);
            wd.motion_model_poses.emplace_back(poses[idx]);
            wd.timestamps.emplace_back(timestamps[idx]);

            const TaitBryanPose tb = pose_tait_bryan_from_affine_matrix(poses[idx]);
            wd.imu_angles.emplace_back(tb.om, tb.fi, tb.ka);

            if (!accelerations.empty())
                wd.imu_acc.emplace_back(accelerations[idx]);
        }

        std::vector<Point3Di> points;

        // the points up to the next window's first node: those after this window's last node belong to that node
        const double points_end = end_idx < timestamps.size() ? timestamps[end_idx].first : wd.timestamps.back().first;
        for (size_t index = 0; index < pointsPerFile.size(); index++)
        {
            auto lower = std::lower_bound(
                pointsPerFile[index].begin(), pointsPerFile[index].end(),
                wd.timestamps[0].first,
                [](const Point3Di& point, double timestamp)
                {
                    return point.timestamp < timestamp;
                });
            auto upper = std::lower_bound(
                pointsPerFile[index].begin(), pointsPerFile[index].end(),
                points_end,
                [](const Point3Di& point, double timestamp)
                {
                    return point.timestamp < timestamp;
                });
            points.reserve(points.size() + std::distance(lower, upper));
            if (lower != upper)
                points.insert(points.end(), std::make_move_iterator(lower), std::make_move_iterator(upper));
        }

        for (size_t k = 0; k < points.size(); k++)
        {
            Point3Di& p = points[k];
            auto lower = std::lower_bound(wd.timestamps.begin(), wd.timestamps.end(), p.timestamp,
                [](std::pair<double, double> lhs, double rhs) -> bool
                { return lhs.first < rhs; });

            int index_pose = std::distance(wd.timestamps.begin(), lower) - 1;

            if (index_pose >= 0 && index_pose < wd.timestamps.size() &&
                std::abs(p.timestamp - wd.timestamps[index_pose].first) <= 0.01)
                p.index_pose = index_pose;
            else
                p.index_pose = -1;
        }

        auto it = std::remove_if(points.begin(), points.end(),
            [](const Point3Di& p) { return p.index_pose == -1; });
        points.erase(it, points.end());

        if (points.size() <= 1000)
        {
            log_warning(logger) << "window slice " << i + 1 << " dropped: " << points.size() << " points (at most 1000)";
            windows.pop_back();
            dropped_windows++;
        }
        else
        {
            previous_last_idx = end_idx - 1;
            std::vector<Point3Di> intermediate_points;

            if (params.decimation > 0.0 && points.size() > 1000)
                intermediate_points = decimate(points, params.decimation, params.decimation, params.decimation);

            const std::size_t window = windows.size() - 1;

            // ensure we always have intermediate points
            if (!save_window_points(point_store, window, points, intermediate_points.size() > 0 ? intermediate_points : points, logger))
                return false;
        }

        progress.checkpoint();
    }
    progress.progress(n_iter, n_iter);
    log_info(logger) << "silent events: windows dropped for too few points " << dropped_windows;

    if (!windows.empty()) // without one the load says so (OdometryPipeline::load)
        state.m_g = windows[0].poses[0];
    return true;
}

void run_consistency(std::vector<Window> &windows, const OdometryConfig &params, PointStore &point_store, Logger &logger, const std::function<void()> &checkpoint)
{
    log_info(logger) << "Point cloud consistency and trajectory smoothness START";
    // log_stage_timing: the phases of Consistency, summed over the passes
    ConsistencyTiming timing;
    ConsistencyTiming *timing_target = params.log_stage_timing ? &timing : nullptr;
    ConsistencyData data; // the points and the analysis, kept from pass to pass (freed when the run ends)
    for (int i = 0; i < params.num_constistency_iter; i++)
    {
        if (checkpoint)
            checkpoint();
        log_info(logger) << "Iteration " << i + 1 << " of " << params.num_constistency_iter;
        for (int ii = 0; ii < windows.size(); ii++)
        {
            windows[ii].motion_model_poses = windows[ii].poses;
        }
        Consistency(windows, params, point_store, logger, timing_target, &data);
    }
    log_info(logger) << "Point cloud consistency and trajectory smoothness FINISHED";
    if (timing_target)
    {
        const auto line = [&](const char *name, const PhaseTime &t)
        {
            auto msg = log_info(logger);
            msg << "timing consistency " << std::left << std::setw(16) << name << std::right << std::fixed << std::setprecision(1) << std::setw(8) << t.seconds
                << " s " << std::setw(5) << (timing.pass.seconds > 0.0 ? 100.0 * t.seconds / timing.pass.seconds : 0.0) << " %";
        };
        log_info(logger) << "timing consistency " << params.num_constistency_iter << " passes, " << std::fixed << std::setprecision(1) << timing.pass.seconds << " s:";
        line("load_points", timing.load_points);
        line("smoothness", timing.smoothness);
        line("chunk_stage", timing.chunk_stage);
        log_info(logger) << "timing consistency   of which, in thread seconds: chunk_prepare " << std::fixed << std::setprecision(1) << timing.chunk_prepare.seconds
                         << ", update_rgd " << timing.update_rgd.seconds << ", point_loop " << timing.point_loop.seconds;
        line("assemble", timing.assemble);
        line("solve", timing.solve);
        line("apply", timing.apply);
        const double named = timing.load_points.seconds + timing.smoothness.seconds + timing.chunk_stage.seconds +
                             timing.assemble.seconds + timing.solve.seconds + timing.apply.seconds;
        line("other", PhaseTime{timing.pass.seconds - named, 0});
    }
}

namespace
{
ReflectivityParameters reflectivity_parameters(const OdometryConfig &params)
{
    ReflectivityParameters rp;
    rp.min_range_m = params.reflectivity_min_range_m;
    rp.max_incidence_deg = params.reflectivity_max_incidence_deg;
    rp.normal_radius_m = params.reflectivity_normal_radius_m;
    rp.normal_voxel_m = params.reflectivity_normal_voxel_m;
    rp.flatness_max = params.reflectivity_flatness_max;
    rp.saturation_value = params.reflectivity_saturation_value;
    rp.range_k = params.reflectivity_range_k;
    rp.range_ref_m = params.reflectivity_range_ref_m;
    rp.fitted_response = params.reflectivity_response == "fitted";
    return rp;
}

// The normalized reflectivity (reflectivity.h): the normals over the whole placed cloud, and the scale factor and the
// measured response, take two passes over the chunks before they are written; the third pass is save_result's writing
// loop, which places the same points the same way.
std::unique_ptr<ReflectivityNormalizer> measure_reflectivity(std::vector<Window> &chunks, const OdometryConfig &params, PointStore &point_store, Logger &logger)
{
    const auto seconds_since = [](std::chrono::steady_clock::time_point t) { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t).count(); };
    const auto t0 = std::chrono::steady_clock::now();
    std::vector<double> node_times;
    std::vector<Eigen::Affine3d> node_poses;
    for (const auto &chunk : chunks)
        for (size_t j = 0; j < chunk.poses.size(); j++)
        {
            node_times.push_back(chunk.timestamps[j].first);
            node_poses.push_back(chunk.poses[j]);
        }
    auto reflectivity = std::make_unique<ReflectivityNormalizer>(reflectivity_parameters(params), SensorTrack(node_times, node_poses, get_lidar_imu_lever_arm(params)));

    std::vector<Eigen::Vector3d> world;
    std::vector<unsigned short> intensity;
    std::vector<double> timestamps;
    // a chunk's points in world coordinates, placed as in the writing loop
    const auto place_chunk = [&](size_t i)
    {
        std::vector<Point3Di> points;
        if (!point_store.load(PointSet::SessionChunk, i, points))
            log_info(logger) << "problem with point store: session chunk " << i;
        std::vector<Eigen::Vector3d> local;
        intensity.clear();
        timestamps.clear();
        points_to_vector(points, chunks[i].poses, params.threshould_output_filter, nullptr, local, intensity, timestamps, true, false);
        const Eigen::Affine3d &chunk_pose = chunks[i].poses[0];
        world.resize(local.size());
        for (size_t k = 0; k < local.size(); k++)
            world[k] = chunk_pose * local[k];
    };
    for (size_t i = 0; i < chunks.size(); i++)
    {
        place_chunk(i);
        reflectivity->add_to_grid(world);
    }
    reflectivity->finish_grid();
    for (size_t i = 0; i < chunks.size(); i++)
    {
        place_chunk(i);
        reflectivity->add_to_scale(world, intensity, timestamps);
    }
    reflectivity->finish_scale();
    if (const auto &response = reflectivity->response())
    {
        for (const std::string &line : response->summary())
            log_info(logger) << line;
        if (response->use_cosine)
            log_warning(logger) << "reflectivity response NOT USED, the cosine instead: " << response->reason;
    }
    log_info(logger) << "reflectivity: normals and scale factor " << std::fixed << std::setprecision(1) << seconds_since(t0) << " s";
    return reflectivity;
}

// The windows joined into the output's chunks of 51 windows, each chunk's points stored as a SessionChunk; the number of
// points of each window. points_missing(what): points that could not be read or stored.
std::vector<Window> join_windows(const std::vector<Window> &windows, const OdometryConfig &params, PointStore &point_store, Logger &logger,
                                 const std::function<void(const std::string &)> &points_missing, std::vector<int> &point_sizes_per_chunk)
{
    // concatenate data
    std::vector<Window> chunks;
    Window wd;
    int counter = 0;
    int pose_offset = 0;

    std::vector<Point3Di> original_points_to_save;
    int original_points_to_save_counter = 0;
    for (int i = 0; i < windows.size(); i++)
    {
        std::vector<Point3Di> original_points;
        if (!point_store.load(PointSet::WindowOriginal, i, original_points))
            points_missing("the points of window " + std::to_string(i + 1));

        if (i % 1000 == 0)
        {
            log_info(logger) << "processing window " << i + 1 << "/" << (int)windows.size() << " ";
        }
        auto tmp_data = original_points;
        point_sizes_per_chunk.push_back(tmp_data.size());
        for (auto &t : tmp_data)
        {
            t.index_pose += pose_offset;
        }

        wd.poses.insert(std::end(wd.poses),
                                          std::begin(windows[i].poses), std::end(windows[i].poses));

        wd.timestamps.insert(std::end(wd.timestamps),
                                                     std::begin(windows[i].timestamps), std::end(windows[i].timestamps));

        original_points_to_save.insert(std::end(original_points_to_save),
                                       std::begin(tmp_data), std::end(tmp_data));

        wd.imu_angles.insert(std::end(wd.imu_angles), std::begin(windows[i].imu_angles), std::end(windows[i].imu_angles));
        pose_offset += windows[i].poses.size();

        counter++;
        if (counter > 50)
        {
            log_info(logger) << "session chunk " << original_points_to_save_counter;

            if (!point_store.save(PointSet::SessionChunk, original_points_to_save_counter, original_points_to_save))
                points_missing("the points of chunk " + std::to_string(original_points_to_save_counter));

            original_points_to_save_counter++;

            chunks.push_back(wd);
            wd.poses.clear();
            wd.timestamps.clear();
            original_points_to_save.clear();
            wd.imu_angles.clear();

            counter = 0;
            pose_offset = 0;
        }
    }

    if (counter > params.min_counter_concatenated_trajectory_nodes)
    {
        log_info(logger) << "session chunk " << original_points_to_save_counter;

        if (!point_store.save(PointSet::SessionChunk, original_points_to_save_counter, original_points_to_save))
            points_missing("the points of chunk " + std::to_string(original_points_to_save_counter));

        original_points_to_save_counter++;

        chunks.push_back(wd);
    }
    return chunks;
}
} // namespace

std::string save_result(std::vector<Window> &windows, const OdometryConfig &params, const OdometryState &state, const GuiPreferences &gui, double elapsed_time_s, ResultSink &sink, PointStore &point_store, Logger &logger)
{
    std::string missing; // the first points that could not be read back or stored
    const auto points_missing = [&](const std::string &what) {
        log_error(logger) << "saving: " << what << " could not be read or stored";
        if (missing.empty())
            missing = what;
    };
    sink.begin();
    std::vector<int> point_sizes_per_chunk;
    std::vector<Window> chunks = join_windows(windows, params, point_store, logger, points_missing, point_sizes_per_chunk);
    sink.point_sizes(point_sizes_per_chunk);

    const std::unique_ptr<ReflectivityNormalizer> reflectivity = params.normalize_reflectivity ? measure_reflectivity(chunks, params, point_store, logger) : nullptr;
    if (reflectivity && reflectivity->response())
        sink.reflectivity_response(*reflectivity->response());

    std::vector<Eigen::Affine3d> m_poses;
    std::vector<std::vector<int>> index_poses;
    if (params.export_merged_laz)
        sink.open_merged_cloud(reflectivity != nullptr);

    for (int i = 0; i < chunks.size(); i++)
    {
        std::vector<int> index_poses_i;

        std::vector<Eigen::Vector3d> global_pointcloud;
        std::vector<unsigned short> intensity;
        std::vector<double> timestamps;

        std::vector<Point3Di> original_points_to_save;
        if (!point_store.load(PointSet::SessionChunk, i, original_points_to_save))
            points_missing("the points of chunk " + std::to_string(i));

        points_to_vector(
            original_points_to_save, chunks[i].poses,
            params.threshould_output_filter, &index_poses_i, global_pointcloud, intensity, timestamps, true, params.save_index_pose);

        // chunk points are stored relative to the chunk's first pose: back to world coordinates
        std::vector<Eigen::Vector3d> world;
        if (params.export_merged_laz || reflectivity)
        {
            const Eigen::Affine3d &chunk_pose = chunks[i].poses[0];
            world.resize(global_pointcloud.size());
            for (size_t k = 0; k < global_pointcloud.size(); k++)
                world[k] = chunk_pose * global_pointcloud[k];
        }
        // the chunk cloud and the merged cloud carry the same points: the same values by index
        ReflectivityFields fields;
        if (reflectivity)
            reflectivity->apply(world, intensity, timestamps, fields);
        const ReflectivityFields *chunk_fields = reflectivity ? &fields : nullptr;

        sink.chunk_cloud(i, global_pointcloud, intensity, timestamps, chunk_fields);

        if (params.export_merged_laz)
            sink.merged_cloud(world, intensity, timestamps, chunk_fields);
        
        if(params.save_index_pose){
            index_poses.push_back(index_poses_i);
        }
        
        m_poses.push_back(chunks[i].poses[0]);

        // trajectory, relative to the chunk's first node
        std::vector<TrajectoryRow> rows;
        rows.reserve(chunks[i].poses.size());
        for (int j = 0; j < chunks[i].poses.size(); j++)
        {
            auto pose = chunks[i].poses[0].inverse() * chunks[i].poses[j];
            rows.push_back({chunks[i].timestamps[j], pose, chunks[i].imu_angles[j]});
        }
        if (!sink.chunk_trajectory(i, rows))
            return sink.not_written().empty() ? "the trajectory of chunk " + std::to_string(i) : sink.not_written();
    }
    if (params.export_merged_laz)
        sink.close_merged_cloud();
    if (reflectivity)
        log_info(logger) << reflectivity->summary();

    sink.chunk_poses(m_poses);

    if (params.save_index_pose)
        sink.index_poses(index_poses);

    SessionSummary summary;
    summary.trajectory_length_m = state.total_length_of_calculated_trajectory;
    summary.elapsed_seconds = elapsed_time_s;
    summary.decimation = params.decimation;
    summary.threshold_nr_poses = params.threshold_nr_poses;
    summary.index_poses = params.save_index_pose;
    summary.chunk_count = chunks.size();
    sink.session(summary);

    // parameters (loadable TOML) and the processing results report
    sink.parameters(params, state.paths, gui);
    sink.processing_results(params, state, windows, elapsed_time_s);
    return missing.empty() ? sink.not_written() : missing;
}

void save_trajectory_to_ascii(std::vector<Window> &windows, std::string output_file_name)
{
    std::ofstream file;
    file.open(output_file_name);
    for (const auto &wd : windows)
    {
        for (const auto &it : wd.poses)
        {
            file << it(0, 3) << " " << it(1, 3) << " " << it(2, 3) << std::endl;
        }
    }
    file.close();
}

