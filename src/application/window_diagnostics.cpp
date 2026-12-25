#include "window_diagnostics.h"

#include "angle_units.h"
#include "imu_kinematics.h"
#include "scan_to_map.h"
#include "window_steps.h"
#include "window_term_table.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>

namespace
{
    // log_window_diagnostics: what one window did, to see a window that stalls or leaps. All displacements are first node to last
    // node in the world frame: the guess before the iterations (prediction), the result, and what the previous window's final
    // velocity would give over the same time. time_s counts from the first window's first node.
    void log_window_diagnostics(const WindowView &view)
    {
        const OdometryConfig &params = view.params;
        if (!params.log_window_diagnostics)
            return;
        const int i = view.work.i;
        const std::vector<Window> &windows = view.windows;
        const Window &window = view.window();
        const std::vector<Eigen::Affine3d> &guess = view.work.poses_before_optimization;
        const WindowOptimization &optimization = view.work.optimization;
        const PreviousVelocity &previous = view.work.previous;
        const AccTerm &acc_term = view.work.acc_term;
        const Eigen::Matrix3d &lidar_translation_information = view.work.lidar_translation_information;
        const double time_s = window.timestamps.front().first - windows[0].timestamps.front().first;
        const double dt = window.timestamps.back().first - window.timestamps.front().first;
        const Eigen::Vector3d guess_move = guess.back().translation() - guess.front().translation();
        const Eigen::Vector3d result_move = window.poses.back().translation() - window.poses.front().translation();
        const Eigen::Vector3d velocity_move = previous.velocity * dt;
        const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(lidar_translation_information);
        const double ratio = eig.eigenvalues().maxCoeff() > 0.0 ? eig.eigenvalues().minCoeff() / eig.eigenvalues().maxCoeff() : 0.0;
        const auto v = [](const Eigen::Vector3d &x) { std::ostringstream o; o << std::fixed << std::setprecision(3) << x.x() << " " << x.y() << " " << x.z(); return o.str(); };
        log_info(view.logger) << "window diagnostics " << i + 1 << ": t " << std::fixed << std::setprecision(2) << time_s << " s, dt " << dt << " s, iterations "
                              << optimization.last_iteration + 1 << ", delta " << std::scientific << std::setprecision(2) << optimization.delta
                              << std::fixed << ", start " << v(window.poses.front().translation()) << ", guess move " << v(guess_move)
                              << ", result move " << v(result_move) << ", previous-velocity move " << (previous.use ? v(velocity_move) : std::string("none"))
                              << ", result-guess " << v(result_move - guess_move) << ", info ratio " << std::setprecision(3) << ratio << ", weak " << v(eig.eigenvectors().col(0))
                              << ", acc term " << (acc_term.options.enabled ? "on" : "off");
        if (params.imu_always_on)
            log_info(view.logger) << "window diagnostics " << i + 1 << ": velocity start " << v(window.velocity.start) << ", end " << v(window.velocity.end)
                             << ", end sigma " << std::setprecision(3) << std::sqrt(window.velocity.end_covariance.trace() / 3.0) << " m/s";
    }

    // log_weak_axis_diagnostics, windows with an information ratio below 0.45: what holds the window along its weakest direction w.
    //  - prior: the start velocity's jump against its prior (the previous window's end velocity), its chi^2, and the prior's
    //    sigma along w;
    //  - stiffness against a velocity offset along w (node positions moved by d (t - t0) w): the NDT cost's second derivative
    //    (central differences, d = 0.01 m/s), against the velocity prior's 2 w^T C^-1 w and the consecutive-node motion
    //    model's; the accelerometer terms don't see such an offset;
    //  - profile: the NDT cost with the whole window moved along w by -2 .. +2 m in 5 cm steps, and its local minima.
    void log_weak_axis_diagnostics(const WindowView &view)
    {
        const OdometryConfig &params = view.params;
        const Window &window = view.window();
        if (!params.log_weak_axis_diagnostics || window.poses.size() < 2)
            return;
        const int i = view.work.i;
        const AccTerm &acc_term = view.work.acc_term;
        const Eigen::Matrix3d &lidar_translation_information = view.work.lidar_translation_information;
        const std::vector<Point3Di> &intermediate_points = view.work.intermediate_points;
        const OdometryState &state = view.state;
        const ScanToMapOptions &scan_to_map = view.setup.scan_to_map;
        const MotionModelOptions &mm = view.setup.motion_model;
        const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(lidar_translation_information);
        const double largest = eig.eigenvalues().maxCoeff();
        const double ratio = largest > 0.0 ? eig.eigenvalues().minCoeff() / largest : 0.0;
        if (!(largest > 0.0) || ratio >= VerdictLimits{}.weak_ratio)
            return;
        const Eigen::Vector3d w = eig.eigenvectors().col(0);
        const auto cost_at = [&](const std::vector<Eigen::Affine3d> &poses)
        { return ndt_window_cost(intermediate_points, poses, state.buckets_indoor, state.buckets_outdoor, scan_to_map, ndt_noise(scan_to_map)); };
        const double c0 = cost_at(window.poses);

        // velocity prior
        const Eigen::Matrix3d C = acc_term.options.velocity_prior_cov;
        const Eigen::Vector3d jump = window.velocity.start - acc_term.options.velocity_prior_mean;
        const Eigen::Matrix3d Ci = C.inverse();
        const double chi2 = jump.dot(Ci * jump);
        const double prior_sigma_w = std::sqrt(std::max(w.dot(C * w), 0.0));

        // stiffness against a velocity offset along w
        const double t0 = window.timestamps.front().first, d = 0.01;
        const auto stretched = [&](double dv)
        {
            std::vector<Eigen::Affine3d> poses = window.poses;
            for (size_t k = 0; k < poses.size(); k++)
                poses[k].translation() += dv * (window.timestamps[k].first - t0) * w;
            return poses;
        };
        const double ndt_stiffness = (cost_at(stretched(d)) + cost_at(stretched(-d)) - 2.0 * c0) / (d * d);
        const double prior_stiffness = 2.0 * w.dot(Ci * w);
        double motion_stiffness = 0.0;
        if (mm.x_sigma_m > 0.0 && mm.y_sigma_m > 0.0 && mm.z_sigma_m > 0.0)
            for (size_t k = 1; k < window.poses.size(); k++)
            {
                const double dt = window.timestamps[k].first - window.timestamps[k - 1].first;
                const Eigen::Vector3d local = window.poses[k - 1].linear().transpose() * w;
                motion_stiffness += 2.0 * dt * dt *
                                    (local.x() * local.x() / (mm.x_sigma_m * mm.x_sigma_m) + local.y() * local.y() / (mm.y_sigma_m * mm.y_sigma_m) +
                                     local.z() * local.z() / (mm.z_sigma_m * mm.z_sigma_m));
            }

        // cost profile along w
        std::vector<double> profile;
        for (int k = -40; k <= 40; k++)
        {
            std::vector<Eigen::Affine3d> poses = window.poses;
            for (auto &p : poses)
                p.translation() += 0.05 * k * w;
            profile.push_back(cost_at(poses));
        }
        auto line = log_info(view.logger);
        line << "window diagnostics " << i + 1 << ": weak axis " << std::fixed << std::setprecision(2) << w.x() << " " << w.y() << " " << w.z()
             << " (ratio " << std::setprecision(3) << ratio << "); start-velocity jump " << std::setprecision(3) << jump.x() << " " << jump.y() << " "
             << jump.z() << " m/s, chi2 " << std::setprecision(1) << chi2 << ", prior sigma along it " << std::setprecision(4) << prior_sigma_w
             << " m/s; stiffness against a velocity offset along it [cost/(m/s)^2]: ndt " << std::scientific << std::setprecision(2) << ndt_stiffness
             << ", velocity prior " << prior_stiffness << ", motion model " << motion_stiffness << std::fixed << "; ndt cost " << std::setprecision(1) << c0
             << ", profile minima [m: cost - cost(0)]:";
        for (int k = 0; k < static_cast<int>(profile.size()); k++)
        {
            const bool left = k == 0 || profile[k] < profile[k - 1];
            const bool right = k + 1 == static_cast<int>(profile.size()) || profile[k] <= profile[k + 1];
            if (left && right)
                line << " " << std::setprecision(2) << 0.05 * (k - 40) << ":" << std::setprecision(1) << profile[k] - c0;
        }
    }

    // log_window_diagnostics: what holds the window's heading.
    //  - yaw correction: the rotation about the world z axis from the guess (the prediction before the iterations) to the
    //    result, at the first and the last node [deg]; also the last node's heading [deg];
    //  - yaw stiffness: the NDT cost's second derivative against a rotation of the whole window about the world z axis
    //    through the mean node position (central differences, 0.1 deg) [cost/deg^2].
    void log_heading_diagnostics(const WindowView &view)
    {
        const OdometryConfig &params = view.params;
        const Window &window = view.window();
        const std::vector<Eigen::Affine3d> &guess = view.work.poses_before_optimization;
        if (!params.log_window_diagnostics || window.poses.empty() || guess.size() != window.poses.size())
            return;
        const int i = view.work.i;
        const std::vector<Point3Di> &intermediate_points = view.work.intermediate_points;
        const OdometryState &state = view.state;
        const ScanToMapOptions &scan_to_map = view.setup.scan_to_map;
        const auto yaw_between = [](const Eigen::Matrix3d &from, const Eigen::Matrix3d &to)
        {
            const Eigen::AngleAxisd aa(to * from.transpose());
            return aa.angle() * aa.axis().z() * RAD_TO_DEG;
        };
        const double yaw_first = yaw_between(guess.front().linear(), window.poses.front().linear());
        const double yaw_last = yaw_between(guess.back().linear(), window.poses.back().linear());
        const Eigen::Matrix3d &r = window.poses.back().linear();
        const double heading = std::atan2(r(1, 0), r(0, 0)) * RAD_TO_DEG;

        Eigen::Vector3d centre = Eigen::Vector3d::Zero();
        for (const auto &p : window.poses)
            centre += p.translation();
        centre /= static_cast<double>(window.poses.size());
        const double step_deg = 0.1;
        const auto rotated = [&](double deg)
        {
            const Eigen::Matrix3d rz = Eigen::AngleAxisd(deg * DEG_TO_RAD, Eigen::Vector3d::UnitZ()).toRotationMatrix();
            std::vector<Eigen::Affine3d> poses = window.poses;
            for (auto &p : poses)
            {
                p.linear() = rz * p.linear();
                p.translation() = rz * (p.translation() - centre) + centre;
            }
            return poses;
        };
        const auto cost = [&](const std::vector<Eigen::Affine3d> &poses)
        { return ndt_window_cost(intermediate_points, poses, state.buckets_indoor, state.buckets_outdoor, scan_to_map, ndt_noise(scan_to_map)); };
        const double stiffness = (cost(rotated(step_deg)) + cost(rotated(-step_deg)) - 2.0 * cost(window.poses)) / (step_deg * step_deg);
        log_info(view.logger) << "window diagnostics " << i + 1 << ": heading " << std::fixed << std::setprecision(3) << heading << " deg, yaw correction first "
                              << yaw_first << " last " << yaw_last << " deg; yaw stiffness " << std::scientific << std::setprecision(3) << stiffness
                              << " cost/deg^2";
    }

    // log_window_diagnostics: how the accelerometer fits the optimized trajectory. Anchor nodes ~50 ms apart; per triple the
    // change of the trajectory's velocity is compared with the mean of R f - g over the same time, as an acceleration
    // residual (IMU minus LiDAR) [m/s^2]. Logged: its mean in the world and in the body frame (at the middle anchor), the rms
    // around the mean, the longest IMU sample spacing, and whether the window rests. The world mean's horizontal part is
    // what a tilt of |h| / g would leak; a body-frame mean that stays put from window to window is a bias.
    void log_accelerometer_fit(const WindowView &view)
    {
        const OdometryConfig &params = view.params;
        const Window &window = view.window();
        const OdometryRunSetup &setup = view.setup;
        const WindowLoopCarry &carry = view.carry;
        const int n = static_cast<int>(window.poses.size());
        if (!params.log_window_diagnostics || !setup.have_acc || carry.acc_gravity.squaredNorm() == 0.0 ||
            window.timestamps.size() != window.poses.size() || window.imu_acc.size() != window.poses.size() || n < 3)
            return;
        const int i = view.work.i;
        const AccTerm &acc_term = view.work.acc_term;
        const Eigen::Matrix3d &lidar_translation_information = view.work.lidar_translation_information;
        constexpr double span_s = 0.05;
        const double to_mps2 = 9.80665 / carry.acc_gravity.norm();
        std::vector<Eigen::Vector3d> a(n);
        for (int k = 0; k < n; k++)
            a[k] = (rotation_of(window.poses[k]) * window.imu_acc[k] - carry.acc_gravity) * to_mps2;
        std::vector<int> anchors{0};
        for (int k = 1; k < n; k++)
            if (window.timestamps[k].first - window.timestamps[anchors.back()].first >= span_s)
                anchors.push_back(k);
        std::vector<Eigen::Vector3d> world, body;
        for (size_t j = 1; j + 1 < anchors.size(); j++)
        {
            const int A = anchors[j - 1], B = anchors[j], C = anchors[j + 1];
            const double tA = window.timestamps[A].first, tB = window.timestamps[B].first, tC = window.timestamps[C].first;
            const double m1 = 0.5 * (tA + tB), m2 = 0.5 * (tB + tC), tau = m2 - m1;
            const Eigen::Vector3d dv = (window.poses[C].translation() - window.poses[B].translation()) / (tC - tB) -
                                       (window.poses[B].translation() - window.poses[A].translation()) / (tB - tA);
            Eigen::Vector3d sum = Eigen::Vector3d::Zero();
            double weight = 0.0;
            for (int k = A; k < C; k++)
            {
                const double s0 = std::max(window.timestamps[k].first, m1), s1 = std::min(window.timestamps[k + 1].first, m2);
                if (s1 > s0)
                {
                    sum += a[k] * (s1 - s0);
                    weight += s1 - s0;
                }
            }
            if (weight <= 0.0 || tau <= 0.0)
                continue;
            world.push_back(sum / weight - dv / tau);
            body.push_back(rotation_of(window.poses[B]).conjugate() * world.back());
        }
        if (world.empty())
            return;
        Eigen::Vector3d world_mean = Eigen::Vector3d::Zero(), body_mean = Eigen::Vector3d::Zero();
        for (size_t k = 0; k < world.size(); k++)
        {
            world_mean += world[k] / double(world.size());
            body_mean += body[k] / double(world.size());
        }
        double rest = 0.0;
        for (const auto &w : world)
            rest += (w - world_mean).squaredNorm() / double(world.size());
        double max_gap = 0.0;
        for (int k = 1; k < n; k++)
            max_gap = std::max(max_gap, window.timestamps[k].first - window.timestamps[k - 1].first);
        const bool at_rest = window_rests(window.poses, window.timestamps, window.imu_acc, window.imu_angles, setup.gravity_norm,
                                          params.zero_velocity_acc_threshold_mps2, params.zero_velocity_gyro_threshold_deg_s * DEG_TO_RAD);
        const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(lidar_translation_information);
        const double ratio = eig.eigenvalues().maxCoeff() > 0.0 ? eig.eigenvalues().minCoeff() / eig.eigenvalues().maxCoeff() : 0.0;
        const auto v = [](const Eigen::Vector3d &x) { std::ostringstream o; o << std::fixed << std::setprecision(4) << x.x() << " " << x.y() << " " << x.z(); return o.str(); };
        log_info(view.logger) << "accelerometer fit " << i + 1 << ": ratio " << std::fixed << std::setprecision(3) << ratio << ", acc term "
                              << (acc_term.options.enabled ? 1 : 0) << ", triples " << world.size() << ", world mean " << v(world_mean)
                              << ", body mean " << v(body_mean) << ", rms " << std::setprecision(4) << std::sqrt(rest) << ", max gap ms "
                              << std::setprecision(2) << max_gap * 1000.0 << ", rest " << (at_rest ? 1 : 0);
    }
}

void log_window_result(int i, size_t n_windows, const WindowOptimization &optimization, double acc_distance, double elapsed_s,
                       const OdometryConfig &params, Logger &logger)
{
    auto msg = log_info(logger);
    msg << "finished at iteration " << optimization.last_iteration + 1 << "/" << params.nr_iter;
    if (params.lm_step_check)
        msg << " (" << optimization.rejected_steps << " steps rejected, cost " << std::scientific << std::setprecision(4)
            << optimization.cost.total << std::defaultfloat << ", matched " << optimization.cost.matched << ", unmatched "
            << optimization.cost.unmatched << ")";
    msg << " optimizing window " << i + 1 << "/" << n_windows
        << " with acc_distance " << std::fixed << std::setprecision(2) << acc_distance << "[m] in "
        << std::fixed << std::setprecision(2) << elapsed_s
        << "[s], delta ";
    if (optimization.delta >= params.convergence_delta_threshold)
        msg << std::setprecision(10) << optimization.delta << (optimization.stop == LmStop::converged ? " (settled)" : "!!!");
    else
        msg << "< " << std::setprecision(1) << std::scientific << params.convergence_delta_threshold;
}

void log_window_details(const WindowView &view)
{
    log_window_diagnostics(view);
    log_accelerometer_fit(view);
    log_weak_axis_diagnostics(view);
    log_heading_diagnostics(view);
}

WindowEvidence window_evidence(const WindowView &view, const WindowTermRecord *record)
{
    const WindowWork &w = view.work;
    const Window &window = view.window();
    WindowEvidence e;
    e.window = w.i + 1;
    if (!window.timestamps.empty() && !view.windows[0].timestamps.empty())
        e.time_s = window.timestamps.front().first - view.windows[0].timestamps.front().first;
    if (!window.poses.empty() && w.poses_before_optimization.size() == window.poses.size())
    {
        // as log_heading_diagnostics' "yaw correction last", and its horizontal components
        const Eigen::AngleAxisd aa(window.poses.back().linear() * w.poses_before_optimization.back().linear().transpose());
        e.heading_bend_deg = aa.angle() * aa.axis().z() * RAD_TO_DEG;
        e.roll_bend_deg = aa.angle() * aa.axis().x() * RAD_TO_DEG;
        e.pitch_bend_deg = aa.angle() * aa.axis().y() * RAD_TO_DEG;
    }
    if (w.acc_term.options.enabled)
    {
        e.speed_mps = window.velocity.end.norm();
        const Eigen::Vector3d jump = window.velocity.start - w.acc_term.options.velocity_prior_mean;
        const Eigen::Matrix3d Ci = w.acc_term.options.velocity_prior_cov.inverse();
        e.velocity_chi2 = jump.dot(Ci * jump);
    }
    if (w.rotation_options.estimate_bias)
        e.max_bias_deg_s = (window.gyro_bias.mean * RAD_TO_DEG).cwiseAbs().maxCoeff();
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(w.lidar_translation_information);
    if (eig.eigenvalues().maxCoeff() > 0.0)
        e.information_ratio = eig.eigenvalues().minCoeff() / eig.eigenvalues().maxCoeff();
    e.stop = w.optimization.stop;
    e.iterations = w.optimization.last_iteration + 1;
    e.lm_factor = w.optimization.lm_factor;
    e.rejected_steps = w.optimization.rejected_steps;
    e.steps_not_applied = w.steps_not_applied;
    e.big_jump_nodes = w.big_jump_nodes;
    e.moves = honesty_readings(w.optimization.honesty);
    if (record && record->result.failure.empty())
        for (const WindowTermRow &row : record->result.rows)
        {
            if (row.name == "total")
            {
                double largest = 0.0;
                for (int m = 0; m < 3; m++)
                    for (int d = 0; d < kTermDirections; d++)
                        if (std::isfinite(row.pull[m][d]))
                            largest = std::max(largest, std::abs(row.pull[m][d]));
                e.remaining_step_m = largest;
            }
        }
    if (record && record->result.failure.empty())
    {
        double ndt = 0.0, total = 0.0;
        for (const WindowTermRow &row : record->result.rows)
        {
            if (row.name == "ndt_indoor" || row.name == "ndt_outdoor")
                ndt += row.weight[1][0];
            if (row.name == "total")
                total = row.weight[1][0];
        }
        if (total > 0.0)
            e.lidar_share_along = ndt / total;
    }
    return e;
}
