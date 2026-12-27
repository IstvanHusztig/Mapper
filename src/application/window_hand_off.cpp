#include "window_hand_off.h"

#include "imu_kinematics.h"
#include "lost_hold_step.h"
#include "reference_map_step.h"
#include "surface_pattern_step.h"
#include "window_steps.h"

WindowLoopCarry start_carry(const OdometryRunSetup &setup, const Window &first)
{
    WindowLoopCarry c;
    c.bias.covariance = Eigen::Matrix3d::Identity() * (setup.bias_sigma0_rad * setup.bias_sigma0_rad);
    // accelerometer term: gravity in the odometry frame [accelerometer units], taken from the first window
    // (the recording starts at rest); the acceleration offset e is folded into it after every window
    if (setup.always_on)
    {
        for (size_t k = 0; k < first.imu_acc.size(); k++)
            c.acc_gravity += rotation_of(first.poses[k]) * first.imu_acc[k];
        c.acc_gravity /= double(first.imu_acc.size());
    }
    c.acc_offset_cov = Eigen::Matrix3d::Identity() * (setup.acc_offset_sigma0 * setup.acc_offset_sigma0);
    return c;
}

bool add_window_distance(Window &window, const std::vector<Eigen::Affine3d> &poses_before_optimization, WindowLoopCarry &carry,
                         double &ts_failure, Logger &logger)
{
    auto acc_distance_tmp = carry.acc_distance;
    carry.acc_distance += ((window.poses[0].inverse()) *
                     window.poses[window.poses.size() - 1])
                        .translation()
                        .norm();

    if (!(carry.acc_distance == carry.acc_distance)) // NaN check
    {
        window.poses = poses_before_optimization;
        log_info(logger) << "CHALLENGING DATA OCCURED!!!";
        carry.acc_distance = acc_distance_tmp;
        log_info(logger) << "please split data set into subsets";
        ts_failure = window.timestamps[0].first;
        log_info(logger) << "calculations canceled for TIMESTAMP: " << (long long int)window.timestamps[0].first;
        return false;
    }
    return true;
}

HandOff hand_on_window(WindowLoop &loop, std::vector<Window> &windows, std::size_t i, const std::vector<Point3Di> &points,
                       const HandOffContext &context)
{
    HandOff done;
    keep_surface_reference(loop.setup.surface_pattern, points, windows[i], loop.carry);
    if (context.params.use_place_after_lost_hold)
        done.move = follow_lost_hold(points, windows, i, loop.carry, context.logger);
    if (i + 1 < windows.size())
        place_window_after(windows[i + 1], end_to_continue_from(windows, i, loop.carry));

    PhaseTimer map_timer(context.map_timing);
    const MapUpdate map = add_window_to_map(points, windows[i], i, loop.carry, context.state, context.params, context.point_store);
    done.map_rebuilt = map.rebuilt;
    done.error = map.error;
    map_timer.stop();

    if (i > 1)
        context.state.consecutive_distance += (windows[i - 1].poses[0].translation() - windows[i - 2].poses[0].translation()).norm();
    return done;
}
