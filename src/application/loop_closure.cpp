#include "loop_closure.h"
#include "cloud_registration.h"
#include "loop_closure_capture.h"
#include "loop_edge_reading.h"
#include "holdout.h"
#include "chi_square.h"
#include "service_ports.h"
#include <transformations.h>
#include <python-scripts/constraints/relative_pose_tait_bryan_wc_jacobian.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <numbers>
#include <cmath>
#include <deque>
#include <map>
#include <functional>
#include <optional>
#include <tuple>
#include <iomanip>
#include <limits>
#include <cstdio>
#include <sstream>
#include <string>
#include <unordered_set>

using namespace cloud_registration;

namespace
{
    constexpr double DEG = M_PI / 180.0;

    void add_relative_pose_edge(std::vector<Eigen::Triplet<double>> &A, Eigen::VectorXd &b, const std::vector<TaitBryanPose> &poses,
                                int from, int to, const Eigen::Matrix<double, 6, 1> &measurement_in, double w_t, double w_r)
    {
        const TaitBryanPose &p1 = poses[from];
        const TaitBryanPose &p2 = poses[to];
        // the angle residuals wrapped into (-pi, pi] as in relative_pose_edge_cost: the measurement's angles are shifted by
        // whole turns, so an edge whose relative yaw is near +-180 deg doesn't see a residual of 360 deg after a small step
        Eigen::Matrix<double, 6, 1> delta;
        relative_pose_obs_eq_tait_bryan_wc_case1_simplified_1(delta, p1.px, p1.py, p1.pz, p1.om, p1.fi, p1.ka, p2.px, p2.py, p2.pz, p2.om, p2.fi, p2.ka,
                                                              measurement_in(0), measurement_in(1), measurement_in(2),
                                                              measurement_in(3), measurement_in(4), measurement_in(5));
        Eigen::Matrix<double, 6, 1> measurement = measurement_in;
        for (int r = 3; r < 6; r++)
            measurement(r) -= delta(r) - std::remainder(delta(r), 2.0 * M_PI);
        Eigen::Matrix<double, 12, 12> AtPA;
        relative_pose_obs_eq_tait_bryan_wc_case1_AtPA_simplified(AtPA, p1.px, p1.py, p1.pz, p1.om, p1.fi, p1.ka,
                                                                 p2.px, p2.py, p2.pz, p2.om, p2.fi, p2.ka, w_t, w_t, w_t, w_r, w_r, w_r);
        Eigen::Matrix<double, 12, 1> AtPB;
        relative_pose_obs_eq_tait_bryan_wc_case1_AtPB_simplified(AtPB, p1.px, p1.py, p1.pz, p1.om, p1.fi, p1.ka,
                                                                 p2.px, p2.py, p2.pz, p2.om, p2.fi, p2.ka,
                                                                 measurement(0), measurement(1), measurement(2),
                                                                 measurement(3), measurement(4), measurement(5), w_t, w_t, w_t, w_r, w_r, w_r);
        const int c[2] = {from * 6, to * 6};
        for (int r = 0; r < 12; r++)
        {
            for (int col = 0; col < 12; col++)
                A.emplace_back(c[r / 6] + r % 6, c[col / 6] + col % 6, AtPA(r, col));
            b(c[r / 6] + r % 6) -= AtPB(r);
        }
    }

    // weighted squared error of one relative-pose edge
    double relative_pose_edge_cost(const std::vector<TaitBryanPose> &poses, int from, int to, const Eigen::Matrix<double, 6, 1> &measurement,
                                   double w_t, double w_r)
    {
        const TaitBryanPose &p1 = poses[from];
        const TaitBryanPose &p2 = poses[to];
        Eigen::Matrix<double, 6, 1> delta;
        relative_pose_obs_eq_tait_bryan_wc_case1_simplified_1(delta, p1.px, p1.py, p1.pz, p1.om, p1.fi, p1.ka, p2.px, p2.py, p2.pz, p2.om, p2.fi, p2.ka,
                                                              measurement(0), measurement(1), measurement(2), measurement(3), measurement(4), measurement(5));
        // the angle residuals wrapped into (-pi, pi]: a pose at yaw +-180 deg must not count as 360 deg off
        for (int r = 3; r < 6; r++)
            delta(r) = std::remainder(delta(r), 2.0 * M_PI);
        return w_t * delta.head<3>().squaredNorm() + w_r * delta.tail<3>().squaredNorm();
    }

    // an information edge's residual (measurement minus the relative pose of the two poses), angles wrapped into (-pi, pi]
    Eigen::Matrix<double, 6, 1> information_edge_residual(const TaitBryanPose &p1, const TaitBryanPose &p2, const Eigen::Matrix<double, 6, 1> &m)
    {
        Eigen::Matrix<double, 6, 1> delta;
        relative_pose_obs_eq_tait_bryan_wc_case1_simplified_1(delta, p1.px, p1.py, p1.pz, p1.om, p1.fi, p1.ka, p2.px, p2.py, p2.pz, p2.om, p2.fi, p2.ka,
                                                              m(0), m(1), m(2), m(3), m(4), m(5));
        for (int r = 3; r < 6; r++)
            delta(r) = std::remainder(delta(r), 2.0 * M_PI);
        return delta;
    }

    // its Gauss-Newton terms: A += J^T omega J, b -= J^T omega delta (the generator's convention for AtPA / AtPB)
    void add_information_edge(std::vector<Eigen::Triplet<double>> &A, Eigen::VectorXd &b, const std::vector<TaitBryanPose> &poses, int from, int to,
                              const Eigen::Matrix<double, 6, 1> &measurement, const Eigen::Matrix<double, 6, 6> &omega)
    {
        const TaitBryanPose &p1 = poses[from];
        const TaitBryanPose &p2 = poses[to];
        const Eigen::Matrix<double, 6, 1> delta = information_edge_residual(p1, p2, measurement);
        Eigen::Matrix<double, 6, 12, Eigen::RowMajor> J;
        relative_pose_obs_eq_tait_bryan_wc_case1_jacobian(J, p1.px, p1.py, p1.pz, p1.om, p1.fi, p1.ka, p2.px, p2.py, p2.pz, p2.om, p2.fi, p2.ka);
        const Eigen::Matrix<double, 12, 12> H = J.transpose() * omega * J;
        const Eigen::Matrix<double, 12, 1> g = J.transpose() * omega * delta;
        const int c[2] = {from * 6, to * 6};
        for (int r = 0; r < 12; r++)
        {
            for (int col = 0; col < 12; col++)
                A.emplace_back(c[r / 6] + r % 6, c[col / 6] + col % 6, H(r, col));
            b(c[r / 6] + r % 6) -= g(r);
        }
    }

    // the Tait-Bryan parameters of a pose, as a vector
    Eigen::Matrix<double, 6, 1> pose_vector(const Eigen::Affine3d &T)
    {
        const TaitBryanPose p = pose_tait_bryan_from_affine_matrix(T);
        Eigen::Matrix<double, 6, 1> v;
        v << p.px, p.py, p.pz, p.om, p.fi, p.ka;
        return v;
    }

    Eigen::Affine3d pose_from_vector(const Eigen::Matrix<double, 6, 1> &v)
    {
        TaitBryanPose p;
        p.px = v(0);
        p.py = v(1);
        p.pz = v(2);
        p.om = v(3);
        p.fi = v(4);
        p.ka = v(5);
        return affine_matrix_from_pose_tait_bryan(p);
    }

    // Jacobian (central differences) of a 6-vector function of a 6-parameter perturbation; angle outputs wrapped
    template <typename F>
    Eigen::Matrix<double, 6, 6> numeric_jacobian(const F &f)
    {
        constexpr double h = 1e-6;
        Eigen::Matrix<double, 6, 6> G;
        for (int k = 0; k < 6; k++)
        {
            Eigen::Matrix<double, 6, 1> e = Eigen::Matrix<double, 6, 1>::Zero();
            e(k) = h;
            Eigen::Matrix<double, 6, 1> d = f(e) - f(-e);
            for (int r = 3; r < 6; r++)
                d(r) = std::remainder(d(r), 2.0 * M_PI);
            G.col(k) = d / (2.0 * h);
        }
        return G;
    }

    Eigen::Matrix<double, 6, 1> relative_measurement(const Eigen::Affine3d &a, const Eigen::Affine3d &b);

    // the edge's measurement as a function of a perturbation of the correction's Tait-Bryan parameters
    Eigen::Matrix<double, 6, 6> measurement_jacobian(const Eigen::Affine3d &pose_i, const Eigen::Affine3d &pose_j, const Eigen::Affine3d &correction)
    {
        const Eigen::Matrix<double, 6, 1> c = pose_vector(correction);
        return numeric_jacobian([&](const Eigen::Matrix<double, 6, 1> &e) { return relative_measurement(pose_i, pose_from_vector(c + e) * pose_j); });
    }

    // a symmetric matrix with its negative eigenvalues (rounding) set to zero
    Eigen::Matrix<double, 6, 6> clip_negative(const Eigen::Matrix<double, 6, 6> &M)
    {
        const Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> eig(0.5 * (M + M.transpose()));
        return eig.eigenvectors() * eig.eigenvalues().cwiseMax(0.0).asDiagonal() * eig.eigenvectors().transpose();
    }

    Eigen::Matrix<double, 6, 1> relative_measurement(const Eigen::Affine3d &a, const Eigen::Affine3d &b)
    {
        const TaitBryanPose p1 = pose_tait_bryan_from_affine_matrix(a);
        const TaitBryanPose p2 = pose_tait_bryan_from_affine_matrix(b);
        Eigen::Matrix<double, 6, 1> m;
        relative_pose_tait_bryan_wc_case1_simplified_1(m, p1.px, p1.py, p1.pz, p1.om, p1.fi, p1.ka, p2.px, p2.py, p2.pz, p2.om, p2.fi, p2.ka);
        return m;
    }
} // namespace

Eigen::Matrix<double, 6, 6> loop_edge_information(const Eigen::Affine3d &pose_i, const Eigen::Affine3d &pose_j, const Eigen::Affine3d &correction,
                                                  const Eigen::Matrix<double, 6, 6> &H, bool free_height, double sigma_m, bool &ok)
{
    ok = false;
    const Eigen::Matrix<double, 6, 6> G = measurement_jacobian(pose_i, pose_j, correction);
    const Eigen::FullPivLU<Eigen::Matrix<double, 6, 6>> lu(G);
    if (!G.allFinite() || !H.allFinite() || lu.rcond() < 1e-9)
        return Eigen::Matrix<double, 6, 6>::Zero();
    const Eigen::Matrix<double, 6, 6> Gi = lu.inverse();
    Eigen::Matrix<double, 6, 6> omega = clip_negative(Gi.transpose() * H * Gi);
    if (free_height)
    {
        // the world-vertical shift of the source (the correction's pz) as a free nuisance parameter: Schur complement
        const Eigen::Matrix<double, 6, 1> u = G.col(2);
        const double uu = u.dot(omega * u);
        if (uu > 1e-12 * omega.trace())
        {
            const Eigen::Matrix<double, 6, 1> w = omega * u;
            omega = clip_negative(omega - w * w.transpose() / uu);
        }
    }
    const double best = Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(omega.topLeftCorner<3, 3>()).eigenvalues()(2);
    if (!(best > 0.0) || !omega.allFinite())
        return Eigen::Matrix<double, 6, 6>::Zero();
    ok = true;
    return omega * (1.0 / (sigma_m * sigma_m) / best);
}

Eigen::Matrix<double, 6, 1> loop_edge_region_sigmas(const Eigen::Affine3d &pose_i, const Eigen::Affine3d &pose_j, const LoopClosureEdge &edge,
                                                    const Eigen::Vector3d &centre)
{
    // the correction perturbed by a move of the centre and a rotation about it (world axes)
    const auto measurement = [&](const Eigen::Matrix<double, 6, 1> &e)
    {
        const Eigen::Vector3d r = e.tail<3>();
        Eigen::Affine3d D = Eigen::Affine3d::Identity();
        D.translate(centre + e.head<3>());
        if (r.norm() > 0.0)
            D.rotate(Eigen::AngleAxisd(r.norm(), r.normalized()));
        D.translate(-centre);
        return relative_measurement(pose_i, D * edge.correction * pose_j);
    };
    const Eigen::Matrix<double, 6, 6> K = numeric_jacobian(measurement);
    const Eigen::Matrix<double, 6, 6> info = K.transpose() * edge.omega * K;
    // a tiny regularization keeps the free directions finite (and very large)
    const Eigen::Matrix<double, 6, 6> cov = (info + Eigen::Matrix<double, 6, 6>::Identity() * (1e-12 * std::max(info.trace(), 1e-30))).inverse();
    Eigen::Matrix<double, 6, 1> s;
    for (int k = 0; k < 6; k++)
        s(k) = std::sqrt(std::max(cov(k, k), 0.0)) / (k < 3 ? 1.0 : DEG);
    return s;
}

LoopOdometryRule loop_odometry_rule(const OdometryConfig &params)
{
    LoopOdometryRule r;
    r.weak_ratio = params.loop_closure_odometry_weak_ratio;
    r.axis_tolerance_deg = params.loop_closure_odometry_axis_tolerance_deg;
    r.accelerometer_error_mps2 = params.loop_closure_odometry_accelerometer_error_mps2;
    r.sigma_m = params.loop_closure_odometry_sigma_m;
    r.sigma_deg = params.loop_closure_odometry_sigma_deg;
    return r;
}

namespace
{
    double median_of(std::vector<double> v)
    {
        std::sort(v.begin(), v.end());
        const size_t n = v.size();
        return n % 2 == 1 ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
    }

    // a window without readings is not readable: never weak, never bridged, never a pace reference
    bool readable_window(const std::optional<WindowReadings> &x)
    {
        return x && std::isfinite(x->information_ratio) && std::isfinite(x->duration_s) && x->duration_s > 0.0 &&
               x->placed_move.allFinite() && x->weak_axis.allFinite() && !x->at_rest;
    }
}

bool loop_window_weak(const std::optional<WindowReadings> &readings, const LoopOdometryRule &rule)
{
    return readable_window(readings) && readings->information_ratio < rule.weak_ratio;
}

bool held_by_pattern(const LoopOdometryRun &run)
{
    const double max_vertical = std::sin(pattern_held_max_slope_deg * std::numbers::pi / 180.0);
    return run.weak_windows > 0 && static_cast<double>(run.travel_measured_windows) >= pattern_held_share * run.weak_windows &&
           std::abs(run.axis.z()) <= max_vertical;
}

namespace
{
    // what a window of a run adds to its uncertainty
    struct RunWindow
    {
        double duration_s = 0.0;
        double pace_error_m = 0.0; // |placed pace - pace around the run| x duration
        double placed_m = 0.0;
        bool travel_measured = false;
    };

    // S1 and S2 over the whole run, as if the surface pattern had measured none of it
    std::array<double, 2> unmeasured_run(const std::vector<RunWindow> &windows, const LoopOdometryRule &rule)
    {
        double t = 0.0, pace_error_m = 0.0;
        for (const RunWindow &w : windows)
        {
            t += w.duration_s;
            pace_error_m += w.pace_error_m;
        }
        return {0.5 * rule.accelerometer_error_mps2 * t * t, pace_error_m};
    }

    // step 3's sigma: S1 and S2 over each gap the surface pattern left unmeasured, its drift over the rest; the pattern is
    // counted on only for the axis's horizontal part, its vertical part keeps S1 and S2 over the whole run
    void set_run_sigma(LoopOdometryRun &r, const std::vector<RunWindow> &windows, const LoopOdometryRule &rule)
    {
        double measured_m = 0.0;
        for (std::size_t j = 0; j < windows.size();)
        {
            if (windows[j].travel_measured)
            {
                measured_m += windows[j++].placed_m;
                continue;
            }
            double gap_s = 0.0, pace_error_m = 0.0;
            for (; j < windows.size() && !windows[j].travel_measured; j++)
            {
                gap_s += windows[j].duration_s;
                pace_error_m += windows[j].pace_error_m;
            }
            r.s1_m = std::hypot(r.s1_m, 0.5 * rule.accelerometer_error_mps2 * gap_s * gap_s);
            r.s2_m = std::hypot(r.s2_m, pace_error_m);
        }
        r.pattern_m = rule.pattern_drift_share * measured_m;
        const double vertical = std::abs(r.axis.z());
        const bool any_measured = std::any_of(windows.begin(), windows.end(), [](const RunWindow &w) { return w.travel_measured; });
        if (any_measured && vertical > 0.0) // a bridged window the pattern measured counts too
        {
            const double level = r.axis.head<2>().norm();
            const auto [s1_run, s2_run] = unmeasured_run(windows, rule);
            r.s1_m = std::hypot(level * r.s1_m, vertical * s1_run);
            r.s2_m = std::hypot(level * r.s2_m, vertical * s2_run);
            r.pattern_m *= level;
        }
        r.sigma_m = std::hypot(std::hypot(r.s1_m, r.s2_m), r.pattern_m);
    }

    // the readings as the weak runs are found in them: which windows can be read and which of those are weak
    struct ReadWindows
    {
        const std::vector<std::optional<WindowReadings>> &readings;
        double axis_cos; // of loop_closure_odometry_axis_tolerance_deg
        std::vector<char> readable, weak;

        ReadWindows(const std::vector<std::optional<WindowReadings>> &r, const LoopOdometryRule &rule)
            : readings(r), axis_cos(std::cos(rule.axis_tolerance_deg * DEG)), readable(r.size()), weak(r.size())
        {
            for (std::size_t k = 0; k < r.size(); k++)
            {
                readable[k] = readable_window(r[k]);
                weak[k] = loop_window_weak(r[k], rule);
            }
        }
        int count() const { return static_cast<int>(readings.size()); }
        const WindowReadings &at(int k) const { return *readings[k]; } // only of a readable window
        double pace(int k) const { return at(k).placed_move.norm() / at(k).duration_s; }
    };

    // the last window of the weak run that starts at k: the next weak ones along the same axis, one readable window that is
    // not weak bridged
    int weak_run_end(const ReadWindows &windows, int k)
    {
        const int W = windows.count();
        const Eigen::Vector3d a0 = windows.at(k).weak_axis;
        const auto same = [&](int j) { return windows.weak[j] && std::abs(windows.at(j).weak_axis.dot(a0)) >= windows.axis_cos; };
        int e = k;
        for (;;)
        {
            if (e + 1 < W && same(e + 1))
                e += 1;
            else if (e + 2 < W && windows.readable[e + 1] && same(e + 2))
                e += 2;
            else
                return e;
        }
    }

    // a run's duration, its counts and its axis: the mean of its weak windows' axes, pointing the way it was placed
    void set_run_axis(LoopOdometryRun &r, const ReadWindows &windows)
    {
        const Eigen::Vector3d a0 = windows.at(r.first_window).weak_axis;
        Eigen::Vector3d axis = Eigen::Vector3d::Zero();
        Eigen::Vector3d placed = Eigen::Vector3d::Zero();
        for (int j = r.first_window; j <= r.last_window; j++)
        {
            placed += windows.at(j).placed_move;
            r.duration_s += windows.at(j).duration_s;
            if (!windows.weak[j])
                continue;
            const double d = windows.at(j).weak_axis.dot(a0);
            axis += windows.at(j).weak_axis * static_cast<double>((d > 0.0) - (d < 0.0));
            r.weak_windows++;
            r.travel_measured_windows += static_cast<int>(windows.at(j).travel_measured());
        }
        axis /= static_cast<double>(r.weak_windows);
        axis.normalize();
        if (placed.dot(axis) < 0.0)
            axis = -axis;
        r.axis = axis;
        for (int j = r.first_window; j <= r.last_window; j++)
            if (windows.weak[j])
                r.largest_axis_angle_deg =
                    std::max(r.largest_axis_angle_deg, std::acos(std::clamp(std::abs(windows.at(j).weak_axis.dot(axis)), 0.0, 1.0)) / DEG);
    }

    // the median pace of the 3 nearest readable windows that are not weak, from a window on in steps of +1 or -1; NaN: none
    double pace_beside_run(const ReadWindows &windows, int from, int step)
    {
        std::vector<double> paces;
        for (int j = from; j >= 0 && j < windows.count() && paces.size() < 3; j += step)
            if (windows.readable[j] && !windows.weak[j])
                paces.push_back(windows.pace(j));
        return paces.empty() ? std::nan("") : median_of(paces);
    }

    // the pace before and after a run; a side without one takes the other's, a run with neither the mean of `along`, its own
    // windows' paces along its axis
    void set_run_paces(LoopOdometryRun &r, const ReadWindows &windows, const std::vector<double> &along)
    {
        double before = pace_beside_run(windows, r.first_window - 1, -1);
        double after = pace_beside_run(windows, r.last_window + 1, 1);
        if (std::isnan(before))
            before = after;
        if (std::isnan(after))
            after = before;
        if (std::isnan(before))
        {
            double sum = 0.0;
            for (double x : along)
                sum += x;
            before = after = sum / static_cast<double>(along.size());
        }
        r.pace_before_mps = before;
        r.pace_after_mps = after;
    }

    // what each window of a run adds to its uncertainty: its pace along the axis against the line from the pace before to
    // the pace after
    std::vector<RunWindow> run_windows(const LoopOdometryRun &r, const ReadWindows &windows, const std::vector<double> &along)
    {
        double elapsed = 0.0;
        std::vector<RunWindow> parts(along.size());
        for (std::size_t j = 0; j < parts.size(); j++)
        {
            const WindowReadings &x = windows.at(r.first_window + static_cast<int>(j));
            elapsed += x.duration_s;
            const double f = (elapsed - x.duration_s / 2.0) / r.duration_s;
            const double expected = r.pace_before_mps + (r.pace_after_mps - r.pace_before_mps) * f;
            parts[j] = {x.duration_s, std::abs(along[j] - expected) * x.duration_s, x.placed_move.norm(), x.travel_measured()};
        }
        return parts;
    }

    // the weak runs of loop_odometry_step_information (its steps 1 to 3), without the steps' shares (only readable windows
    // are read)
    std::vector<LoopOdometryRun> weak_runs(const std::vector<std::optional<WindowReadings>> &readings, const LoopOdometryRule &rule)
    {
        const ReadWindows windows(readings, rule);
        std::vector<LoopOdometryRun> runs;
        for (int k = 0; k < windows.count(); k++)
        {
            if (!windows.weak[k])
                continue;
            LoopOdometryRun r;
            r.first_window = k;
            r.last_window = weak_run_end(windows, k);
            set_run_axis(r, windows);
            std::vector<double> along; // each window's placed pace along the axis
            for (int j = r.first_window; j <= r.last_window; j++)
                along.push_back(windows.at(j).placed_move.dot(r.axis) / windows.at(j).duration_s);
            set_run_paces(r, windows, along);
            set_run_sigma(r, run_windows(r, windows, along), rule);
            runs.push_back(r);
            k = r.last_window;
        }
        return runs;
    }
} // namespace

LoopOdometryInformation loop_odometry_step_information(const std::vector<std::optional<WindowReadings>> &readings,
                                                       const std::vector<LoopClosureSegment> &segments, const LoopOdometryRule &rule)
{
    LoopOdometryInformation out;
    out.runs = weak_runs(readings, rule);
    const int steps = std::max(0, static_cast<int>(segments.size()) - 1);
    std::vector<Eigen::Matrix3d> cov(steps, Eigen::Matrix3d::Identity() * rule.sigma_m * rule.sigma_m);
    for (LoopOdometryRun &r : out.runs)
    {
        for (int k = 0; k < static_cast<int>(segments.size()); k++)
        {
            const int lo = std::max(r.first_window, segments[k].first_window);
            const int hi = std::min(r.last_window, segments[k].last_window);
            if (lo > hi)
                continue;
            double in_segment = 0.0;
            for (int j = lo; j <= hi; j++)
                in_segment += readings[j]->duration_s; // a run's windows all have readings
            const double share = in_segment / r.duration_s;
            if (k == steps)
            {
                r.share_after_last_step += share;
                continue;
            }
            const Eigen::Vector3d along = segments[k].pose.linear().transpose() * r.axis;
            cov[k] += r.sigma_m * r.sigma_m * share * along * along.transpose();
            r.step_shares.emplace_back(k, share);
        }
    }
    const double w_r = 1.0 / std::pow(rule.sigma_deg * DEG, 2);
    for (int k = 0; k < steps; k++)
    {
        Eigen::Matrix<double, 6, 6> omega = Eigen::Matrix<double, 6, 6>::Zero();
        omega.topLeftCorner<3, 3>() = cov[k].inverse();
        omega.bottomRightCorner<3, 3>() = Eigen::Matrix3d::Identity() * w_r;
        out.information.push_back(omega);
    }
    return out;
}

namespace
{
    // the pose graph over the segments' poses: the odometry steps between neighbours and the loop edges
    class SegmentPoseGraph
    {
    public:
        SegmentPoseGraph(const std::vector<Eigen::Affine3d> &initial, const std::vector<LoopClosureEdge> &loops, const OdometryConfig &params,
                         const LoopGraphWeights &weights)
            : loops_(loops), weights_(weights), n_(static_cast<int>(initial.size())),
              odometry_t_(1.0 / std::pow(params.loop_closure_odometry_sigma_m, 2)),
              odometry_r_(1.0 / std::pow(params.loop_closure_odometry_sigma_deg * DEG, 2)),
              loop_t_(1.0 / std::pow(params.loop_closure_edge_sigma_m, 2)), loop_r_(1.0 / std::pow(params.loop_closure_edge_sigma_deg * DEG, 2))
        {
            for (int k = 0; k + 1 < n_; k++)
                steps_.push_back(relative_measurement(initial[k], initial[k + 1]));
            for (const auto &e : loops)
                edges_.push_back(relative_measurement(initial[e.i], e.correction * initial[e.j]));
        }

        // the sum of the squared residuals in sigmas
        double cost(const std::vector<TaitBryanPose> &poses) const
        {
            double c = 0.0;
            for (int k = 0; k + 1 < n_; k++)
                c += weights_.odometry ? information_cost(poses, k, k + 1, steps_[k], (*weights_.odometry)[k])
                                       : relative_pose_edge_cost(poses, k, k + 1, steps_[k], odometry_t_, odometry_r_);
            for (size_t e = 0; e < loops_.size(); e++)
                c += loops_[e].information ? information_cost(poses, loops_[e].i, loops_[e].j, edges_[e], loops_[e].omega)
                                           : relative_pose_edge_cost(poses, loops_[e].i, loops_[e].j, edges_[e], loop_t_, loop_r_);
            return weights_.level ? c + level_cost(*weights_.level, poses) : c;
        }

        // the Gauss-Newton step from these poses, damped by lambda (0: not); none when the system can't be solved
        std::optional<Eigen::VectorXd> step(const std::vector<TaitBryanPose> &poses, double lambda) const
        {
            std::vector<Eigen::Triplet<double>> A;
            const int unknowns = 6 * n_ + (weights_.level ? LEVEL_UNKNOWNS : 0);
            Eigen::VectorXd b = Eigen::VectorXd::Zero(unknowns);
            add_edges(poses, A, b);
            if (weights_.level)
                add_level_terms(*weights_.level, poses, A, b);
            for (int r = 0; r < 6; r++)
                A.emplace_back(r, r, 1e12); // first segment pose fixed
            Eigen::SparseMatrix<double> AtPA(unknowns, unknowns);
            AtPA.setFromTriplets(A.begin(), A.end());
            if (lambda > 0.0)
                for (int r = 0; r < unknowns; r++)
                    AtPA.coeffRef(r, r) *= 1.0 + lambda;
            Eigen::SimplicialCholesky<Eigen::SparseMatrix<double>> solver(AtPA);
            if (solver.info() != Eigen::Success)
                return std::nullopt;
            const Eigen::VectorXd dx = solver.solve(b);
            if (solver.info() != Eigen::Success || !dx.allFinite())
                return std::nullopt;
            return Eigen::VectorXd(dx.head(6 * n_)); // the level's common direction is found again from the poses
        }

    private:
        using Measurement = Eigen::Matrix<double, 6, 1>;

        static double information_cost(const std::vector<TaitBryanPose> &poses, int from, int to, const Measurement &m,
                                       const Eigen::Matrix<double, 6, 6> &omega)
        {
            const Measurement d = information_edge_residual(poses[from], poses[to], m);
            return d.dot(omega * d);
        }

        void add_edges(const std::vector<TaitBryanPose> &poses, std::vector<Eigen::Triplet<double>> &A, Eigen::VectorXd &b) const
        {
            for (int k = 0; k + 1 < n_; k++)
                if (weights_.odometry)
                    add_information_edge(A, b, poses, k, k + 1, steps_[k], (*weights_.odometry)[k]);
                else
                    add_relative_pose_edge(A, b, poses, k, k + 1, steps_[k], odometry_t_, odometry_r_);
            for (size_t e = 0; e < loops_.size(); e++)
                if (loops_[e].information)
                    add_information_edge(A, b, poses, loops_[e].i, loops_[e].j, edges_[e], loops_[e].omega);
                else
                    add_relative_pose_edge(A, b, poses, loops_[e].i, loops_[e].j, edges_[e], loop_t_, loop_r_);
        }

        const std::vector<LoopClosureEdge> &loops_;
        LoopGraphWeights weights_;
        int n_;
        double odometry_t_, odometry_r_, loop_t_, loop_r_; // the fixed sigmas' weights
        std::vector<Measurement> steps_, edges_;           // the odometry steps' and the loop edges' relative poses
    };

    std::vector<TaitBryanPose> moved_poses(std::vector<TaitBryanPose> poses, const Eigen::VectorXd &dx)
    {
        for (int k = 0; k < static_cast<int>(poses.size()); k++)
        {
            poses[k].px += dx(6 * k + 0);
            poses[k].py += dx(6 * k + 1);
            poses[k].pz += dx(6 * k + 2);
            poses[k].om += dx(6 * k + 3);
            poses[k].fi += dx(6 * k + 4);
            poses[k].ka += dx(6 * k + 5);
        }
        return poses;
    }

    void solve_pose_graph(const SegmentPoseGraph &graph, std::vector<TaitBryanPose> &poses)
    {
        double cost = graph.cost(poses);
        double lambda = 0.0; // 0: plain Gauss-Newton; raised only when a step fails to lower the cost
        int iter = 0;
        for (int attempt = 0; attempt < 60 && iter < 30; attempt++)
        {
            const std::optional<Eigen::VectorXd> dx = graph.step(poses, lambda);
            if (!dx)
                return;
            const std::vector<TaitBryanPose> trial = moved_poses(poses, *dx);
            const double trial_cost = graph.cost(trial);
            // a step that doesn't raise the cost beyond rounding is kept; otherwise damp and try again from the same poses
            if (std::isfinite(trial_cost) && trial_cost <= cost * (1.0 + 1e-9) + 1e-12)
            {
                poses = trial;
                cost = trial_cost;
                lambda = lambda > 0.0 ? lambda * 0.1 : 0.0;
                if (lambda < 1e-9)
                    lambda = 0.0;
                iter++;
                if (dx->norm() < 1e-8)
                    return;
            }
            else
            {
                lambda = lambda > 0.0 ? lambda * 10.0 : 1e-3;
                if (lambda > 1e6)
                    return;
            }
        }
    }
} // namespace

std::vector<Eigen::Affine3d> optimize_loop_pose_graph(const std::vector<Eigen::Affine3d> &initial, const std::vector<LoopClosureEdge> &loops,
                                                      const OdometryConfig &params, const LoopGraphWeights &weights)
{
    std::vector<TaitBryanPose> poses;
    for (const auto &p : initial)
        poses.push_back(pose_tait_bryan_from_affine_matrix(p));
    solve_pose_graph(SegmentPoseGraph(initial, loops, params, weights), poses);
    std::vector<Eigen::Affine3d> result;
    for (const auto &p : poses)
        result.push_back(affine_matrix_from_pose_tait_bryan(p));
    return result;
}

std::vector<LoopEdgeResidual> loop_edge_residuals(const std::vector<Eigen::Affine3d> &initial, const std::vector<Eigen::Affine3d> &optimized,
                                                  const std::vector<LoopClosureEdge> &loops)
{
    std::vector<LoopEdgeResidual> out;
    for (const auto &e : loops)
    {
        const Eigen::Affine3d measured = initial[e.i].inverse() * e.correction * initial[e.j];
        const Eigen::Affine3d solved = optimized[e.i].inverse() * optimized[e.j];
        const Eigen::Affine3d d = measured.inverse() * solved;
        LoopEdgeResidual r{d.translation().norm(), Eigen::AngleAxisd(d.linear()).angle() / DEG};
        if (e.information)
        {
            const Eigen::Matrix<double, 6, 1> delta =
                information_edge_residual(pose_tait_bryan_from_affine_matrix(optimized[e.i]), pose_tait_bryan_from_affine_matrix(optimized[e.j]),
                                          relative_measurement(initial[e.i], e.correction * initial[e.j]));
            r.weighted = std::sqrt(std::max(delta.dot(e.omega * delta), 0.0));
        }
        out.push_back(r);
    }
    return out;
}

double loop_pose_graph_cost(const std::vector<Eigen::Affine3d> &initial, const std::vector<Eigen::Affine3d> &optimized,
                            const std::vector<LoopClosureEdge> &loops, const OdometryConfig &params,
                            const LoopGraphWeights &weights)
{
    std::vector<TaitBryanPose> ps;
    for (const auto &p : optimized)
        ps.push_back(pose_tait_bryan_from_affine_matrix(p));
    const double w_odo_t = 1.0 / std::pow(params.loop_closure_odometry_sigma_m, 2);
    const double w_odo_r = 1.0 / std::pow(params.loop_closure_odometry_sigma_deg * DEG, 2);
    double cost = 0.0;
    for (size_t k = 0; k + 1 < initial.size(); k++)
        if (weights.odometry)
        {
            const Eigen::Matrix<double, 6, 1> d = information_edge_residual(ps[k], ps[k + 1], relative_measurement(initial[k], initial[k + 1]));
            cost += d.dot((*weights.odometry)[k] * d);
        }
        else
            cost += relative_pose_edge_cost(ps, static_cast<int>(k), static_cast<int>(k + 1), relative_measurement(initial[k], initial[k + 1]), w_odo_t,
                                            w_odo_r);
    const double w_loop_t = 1.0 / std::pow(params.loop_closure_edge_sigma_m, 2);
    const double w_loop_r = 1.0 / std::pow(params.loop_closure_edge_sigma_deg * DEG, 2);
    for (const auto &e : loops)
    {
        const Eigen::Matrix<double, 6, 1> m = relative_measurement(initial[e.i], e.correction * initial[e.j]);
        if (e.information)
        {
            const Eigen::Matrix<double, 6, 1> d = information_edge_residual(ps[e.i], ps[e.j], m);
            cost += d.dot(e.omega * d);
        }
        else
            cost += relative_pose_edge_cost(ps, e.i, e.j, m, w_loop_t, w_loop_r);
    }
    return weights.level ? cost + level_cost(*weights.level, ps) : cost;
}

size_t loop_edge_to_drop(const std::vector<Eigen::Affine3d> &initial, const std::vector<Eigen::Affine3d> &optimized,
                         const std::vector<LoopClosureEdge> &loops, const OdometryConfig &params,
                         const LoopGraphWeights &weights)
{
    const std::vector<LoopEdgeResidual> residuals = loop_edge_residuals(initial, optimized, loops);
    std::vector<size_t> beyond;
    for (size_t e = 0; e < loops.size(); e++)
        if (loop_edge_drop_ratio(loops[e], residuals[e], params) > 1.0)
            beyond.push_back(e);
    if (beyond.empty())
        return loops.size();
    if (beyond.size() == 1)
        return beyond.front();
    size_t best = beyond.front();
    double best_cost = std::numeric_limits<double>::infinity();
    for (const size_t e : beyond)
    {
        std::vector<LoopClosureEdge> without = loops;
        without.erase(without.begin() + static_cast<std::ptrdiff_t>(e));
        const double cost = loop_pose_graph_cost(initial, optimize_loop_pose_graph(initial, without, params, weights), without, params,
                                                 weights);
        if (cost < best_cost) // ties keep the earlier edge (deterministic)
        {
            best_cost = cost;
            best = e;
        }
    }
    return best;
}

double loop_edge_drop_ratio(const LoopClosureEdge &edge, const LoopEdgeResidual &residual, const OdometryConfig &params)
{
    if (edge.information)
        return residual.weighted * params.loop_closure_edge_sigma_m / params.loop_closure_max_residual_m;
    return std::max(residual.translation_m / params.loop_closure_max_residual_m,
                    residual.angle_deg / params.loop_closure_max_residual_deg);
}

bool loop_edges_share_scans(const LoopClosureEdge &e, const LoopClosureEdge &f)
{
    return f.j == e.j || std::abs(f.i - e.i) <= 2 || std::abs(f.j - e.i) <= 1 || std::abs(e.j - f.i) <= 1;
}

int loop_edge_dof(const LoopClosureEdge &e)
{
    if (!e.information)
        return 6;
    const double largest = e.omega.cwiseAbs().maxCoeff();
    if (!(largest > 0.0))
        return 0;
    const Eigen::JacobiSVD<Eigen::Matrix<double, 6, 6>> svd(e.omega);
    int rank = 0;
    for (int k = 0; k < 6; k++)
        if (svd.singularValues()(k) > 1e-6 * largest)
            rank++;
    return rank;
}

std::vector<LoopMatchTest> loop_match_tests(const std::vector<Eigen::Affine3d> &initial, const std::vector<LoopClosureEdge> &loops,
                                            const OdometryConfig &params, const LoopGraphWeights &weights)
{
    std::vector<LoopMatchTest> out;
    for (size_t e = 0; e < loops.size(); e++)
    {
        LoopMatchTest t;
        std::vector<LoopClosureEdge> rest;
        for (size_t f = 0; f < loops.size(); f++)
        {
            if (f == e)
                continue;
            if (loop_edges_share_scans(loops[e], loops[f]))
                t.held_out++;
            else
                rest.push_back(loops[f]);
        }
        const std::vector<Eigen::Affine3d> without = optimize_loop_pose_graph(initial, rest, params, weights);
        const double c0 = loop_pose_graph_cost(initial, without, rest, params, weights);
        std::vector<LoopClosureEdge> with = rest;
        with.push_back(loops[e]);
        const double c1 = loop_pose_graph_cost(initial, optimize_loop_pose_graph(initial, with, params, weights), with, params,
                                               weights);
        t.t = c1 - c0;
        t.dof = loop_edge_dof(loops[e]);
        t.limit = chi_square_quantile(params.loop_closure_match_check_quantile, t.dof);
        const LoopClosureEdge &x = loops[e];
        const Eigen::Matrix<double, 6, 1> d =
            information_edge_residual(pose_tait_bryan_from_affine_matrix(without[x.i]), pose_tait_bryan_from_affine_matrix(without[x.j]),
                                      relative_measurement(initial[x.i], x.correction * initial[x.j]));
        t.innovation_m = d.head<3>().norm();
        out.push_back(t);
    }
    return out;
}

namespace
{
    // loop_edge_to_drop until no edge is beyond the limits; false: no edge left (outcome all_dropped)
    bool prune_loop_pose_graph(const std::vector<Eigen::Affine3d> &initial, std::vector<LoopClosureEdge> &loops, const OdometryConfig &params,
                               const LoopGraphWeights &weights, Logger &logger, LoopClosureReport &rep,
                               std::vector<Eigen::Affine3d> &optimized, std::vector<LoopEdgeResidual> &residuals)
    {
        // a loop edge the solution disagrees with by more than loop_closure_max_residual_m / _deg is a false match that bends
        // the trajectory (a ghost wall at the revisit): the worst one is dropped and the graph solved again
        for (;;)
        {
            optimized = optimize_loop_pose_graph(initial, loops, params, weights);
            residuals = loop_edge_residuals(initial, optimized, loops);
            if (rep.first_solve.empty())
            {
                rep.first_solve = loops;
                rep.first_solve_residuals = residuals;
            }
            const size_t worst = loop_edge_to_drop(initial, optimized, loops, params, weights);
            if (worst == loops.size())
                return true;
            log_info(logger) << (loops[worst].cross_floor ? "cross-floor " : "") << "loop segments " << loops[worst].i << " -> " << loops[worst].j
                             << " dropped: residual " << std::fixed
                             << std::setprecision(2) << residuals[worst].translation_m << " m " << std::setprecision(1) << residuals[worst].angle_deg
                             << " deg"
                             << (loops[worst].information ? ", weighted " + std::to_string(residuals[worst].weighted * params.loop_closure_edge_sigma_m) + " m"
                                                          : std::string());
            rep.dropped.push_back(loops[worst]);
            rep.dropped_residuals.push_back(residuals[worst]);
            rep.dropped_match_tests.push_back(std::nullopt);
            loops.erase(loops.begin() + static_cast<std::ptrdiff_t>(worst));
            if (loops.empty())
            {
                rep.outcome = "all_dropped";
                log_info(logger) << "loop closure: no loops left";
                return false;
            }
        }
    }

    // an edge whose test means something: at least one degree of freedom, a finite T and limit
    bool match_testable(const LoopMatchTest &t)
    {
        return t.dof > 0 && std::isfinite(t.t) && std::isfinite(t.limit) && t.limit > 0.0;
    }

    // the testable edges, by T / limit, largest first (the earlier one on ties)
    std::vector<size_t> match_tests_by_ratio(const std::vector<LoopMatchTest> &tests)
    {
        std::vector<size_t> order;
        for (size_t e = 0; e < tests.size(); e++)
            if (match_testable(tests[e]))
                order.push_back(e);
        std::stable_sort(order.begin(), order.end(),
                         [&](size_t a, size_t b) { return tests[a].t / tests[a].limit > tests[b].t / tests[b].limit; });
        return order;
    }

    // loop_closure_match_check: while the largest loop_match_tests value is beyond its limit, that edge dropped and the graph
    // pruned again; false: no edge left (outcome all_dropped)
    bool drop_by_match_check(const std::vector<Eigen::Affine3d> &initial, std::vector<LoopClosureEdge> &loops, const OdometryConfig &params,
                             const LoopGraphWeights &weights, Logger &logger, LoopClosureReport &rep, std::vector<Eigen::Affine3d> &optimized,
                             std::vector<LoopEdgeResidual> &residuals)
    {
        int rounds = 0, dropped = 0;
        std::vector<LoopMatchTest> tests;
        std::vector<size_t> order;
        for (;;)
        {
            tests = loop_match_tests(initial, loops, params, weights);
            rounds++;
            order = match_tests_by_ratio(tests);
            if (order.empty())
                break;
            const size_t worst = order.front();
            const LoopMatchTest &t = tests[worst];
            if (!(t.t > t.limit))
                break;
            log_info(logger) << "loop closure match check drops " << loop_edge_name(loops[worst]) << ": T " << std::fixed << std::setprecision(2) << t.t
                             << " (limit " << t.limit << ", " << t.dof << " dof), " << t.held_out << " held out, innovation " << t.innovation_m << " m";
            rep.dropped.push_back(loops[worst]);
            rep.dropped_residuals.push_back(residuals[worst]);
            rep.dropped_match_tests.push_back(t);
            loops.erase(loops.begin() + static_cast<std::ptrdiff_t>(worst));
            dropped++;
            if (loops.empty())
            {
                rep.outcome = "all_dropped";
                log_info(logger) << "loop closure: no loops left";
                return false;
            }
            if (!prune_loop_pose_graph(initial, loops, params, weights, logger, rep, optimized, residuals))
                return false;
        }
        rep.kept_match_tests = tests;
        // the largest values left, by T / limit; the edges that could not be tested (kept)
        auto line = log_info(logger);
        line << "loop closure match check: " << rounds << " round(s), " << order.size() << " edges tested in the last, " << dropped
             << " dropped; largest T left" << std::fixed << std::setprecision(2);
        for (size_t k = 0; k < std::min<size_t>(4, order.size()); k++)
            line << " " << loop_edge_name(loops[order[k]]) << " " << tests[order[k]].t << " (limit " << tests[order[k]].limit << ")";
        if (order.size() < tests.size())
        {
            line << "; " << tests.size() - order.size() << " not testable (no degree of freedom or no finite test value), kept:";
            for (size_t e = 0; e < tests.size(); e++)
                if (!match_testable(tests[e]))
                    line << " " << loop_edge_name(loops[e]);
        }
        return true;
    }
} // namespace

std::optional<std::pair<std::string, std::string>> loop_match_check_refusal(const OdometryConfig &params)
{
    if (!params.loop_closure_match_check)
        return std::nullopt;
    const double q = params.loop_closure_match_check_quantile;
    if (!(std::isfinite(q) && q > 0.0 && q < 1.0))
    {
        std::ostringstream why;
        why << "loop_closure_match_check_quantile = " << q << " is not a probability between 0 and 1 (exclusive)";
        return std::make_pair(std::string("match_check_bad_quantile"), why.str());
    }
    if (!params.loop_closure_odometry_from_readings)
        return std::make_pair(std::string("match_check_without_readings"),
                              std::string("loop_closure_match_check needs loop_closure_odometry_from_readings (on uniform odometry steps it "
                                          "rates true edges across a blind stretch as false)"));
    return std::nullopt;
}

std::optional<LoopBlindTouch> loop_blind_touch(const LoopClosureEdge &e, const std::vector<LoopClosureSegment> &segments,
                                               const std::vector<LoopOdometryRun> &runs, const std::vector<std::pair<int, int>> &stretches,
                                               const std::vector<std::pair<int, int>> &protected_windows)
{
    std::vector<std::pair<int, int>> run_windows;
    for (const LoopOdometryRun &r : runs)
        run_windows.emplace_back(r.first_window, r.last_window);
    using Ranges = std::pair<LoopBlindKind, const std::vector<std::pair<int, int>> *>;
    for (const auto &[kind, ranges] : {Ranges{LoopBlindKind::WeakRun, &run_windows}, Ranges{LoopBlindKind::BlindStretch, &stretches}})
        for (const int s : {e.i, e.j})
            for (size_t r = 0; r < ranges->size(); r++)
            {
                const int first = std::max(segments[s].first_window, (*ranges)[r].first);
                const int last = std::min(segments[s].last_window, (*ranges)[r].second);
                if (first > last)
                    continue;
                for (size_t p = 0; p < protected_windows.size(); p++)
                    if (std::max(first, protected_windows[p].first) <= std::min(last, protected_windows[p].second))
                        return LoopBlindTouch{kind, s, static_cast<int>(r), first, last, static_cast<int>(p)};
            }
    return std::nullopt;
}

const char *loop_blind_kind_name(LoopBlindKind kind)
{
    return kind == LoopBlindKind::WeakRun ? "weak run" : "blind stretch";
}

std::optional<std::pair<std::string, std::string>> loop_skip_blind_edges_refusal(const OdometryConfig &params)
{
    if (params.loop_closure_skip_blind_edges && !params.loop_closure_odometry_from_readings)
        return std::make_pair(std::string("skip_blind_edges_without_readings"),
                              std::string("loop_closure_skip_blind_edges needs loop_closure_odometry_from_readings (the weak runs it "
                                          "leaves out the edges of come from it)"));
    return std::nullopt;
}

std::optional<std::pair<std::string, std::string>> loop_level_refusal(const OdometryConfig &params)
{
    const double sigma = params.loop_closure_level_sigma_deg;
    if (!params.loop_closure_hold_level || (std::isfinite(sigma) && sigma > 0.0))
        return std::nullopt;
    std::ostringstream why;
    why << "loop_closure_level_sigma_deg = " << sigma << " must be above 0 (loop_closure_hold_level = false switches the levelling off)";
    return std::make_pair(std::string("level_bad_sigma"), why.str());
}

std::optional<std::pair<std::string, std::string>> loop_time_support_refusal(const OdometryConfig &params)
{
    if (params.loop_closure_time_support_limit && !params.loop_closure_odometry_from_readings)
        return std::make_pair(std::string("time_support_without_readings"),
                              std::string("loop_closure_time_support_limit needs loop_closure_odometry_from_readings (the weak runs it reads "
                                          "the edges along come from it)"));
    return std::nullopt;
}

bool solve_and_prune_loop_pose_graph(const std::vector<Eigen::Affine3d> &initial, std::vector<LoopClosureEdge> &loops, const OdometryConfig &params,
                                     const LoopGraphWeights &weights, Logger &logger, LoopClosureReport &rep,
                                     std::vector<Eigen::Affine3d> &optimized, std::vector<LoopEdgeResidual> &residuals)
{
    if (params.loop_closure_match_check)
        if (const auto refused = loop_match_check_refusal(params); refused && refused->first != "match_check_without_readings")
        {
            rep.outcome = refused->first;
            log_error(logger) << "loop closure: " << refused->second << "; loop closure not run, trajectory unchanged";
            return false;
        }
    if (!prune_loop_pose_graph(initial, loops, params, weights, logger, rep, optimized, residuals))
        return false;
    if (params.loop_closure_match_check && !drop_by_match_check(initial, loops, params, weights, logger, rep, optimized, residuals))
        return false;
    auto line = log_info(logger);
    line << "loop closure: loop edge residuals [m/deg] (=> cross-floor)" << std::fixed;
    for (size_t e = 0; e < loops.size(); e++)
    {
        line << " " << loops[e].i << (loops[e].cross_floor ? "=>" : "->") << loops[e].j << " " << std::setprecision(2) << residuals[e].translation_m << "/"
             << std::setprecision(1) << residuals[e].angle_deg;
        if (loops[e].information)
            line << "/w" << std::setprecision(2) << residuals[e].weighted * params.loop_closure_edge_sigma_m;
    }
    return true;
}

bool loop_pose_graph_plausible(const std::vector<Eigen::Affine3d> &initial, const std::vector<Eigen::Affine3d> &optimized,
                               const std::vector<LoopClosureEdge> &loops, const OdometryConfig &params, double &max_shift_m,
                               const std::vector<Eigen::Affine3d> *without_loops)
{
    const std::vector<Eigen::Affine3d> &before = without_loops ? *without_loops : initial;
    // movements of the segment anchors (positions), not translations of world-frame transforms, which would also contain
    // the rotation about the world origin
    max_shift_m = 0.0;
    double largest_edge = 0.0;
    for (const auto &e : loops)
        if (e.j >= 0 && static_cast<size_t>(e.j) < initial.size())
            largest_edge = std::max(largest_edge, (e.correction * initial[e.j].translation() - initial[e.j].translation()).norm());
    bool finite = optimized.size() == initial.size();
    for (size_t k = 0; finite && k < optimized.size(); k++)
    {
        finite = optimized[k].matrix().allFinite();
        if (finite)
            max_shift_m = std::max(max_shift_m, (optimized[k].translation() - before[k].translation()).norm());
    }
    return finite && max_shift_m <= params.loop_closure_max_correction_m + largest_edge;
}

std::vector<double> path_at_windows(const std::vector<Window> &windows)
{
    constexpr double min_step_m = 0.1;
    std::vector<double> path(windows.size(), 0.0);
    double walked = 0.0;
    Eigen::Vector3d last = Eigen::Vector3d::Zero();
    bool have_last = false;
    for (size_t w = 0; w < windows.size(); w++)
    {
        if (!windows[w].poses.empty())
        {
            const Eigen::Vector3d p = windows[w].poses.front().translation();
            if (!have_last)
            {
                last = p;
                have_last = true;
            }
            else if ((p - last).norm() >= min_step_m)
            {
                walked += (p - last).norm();
                last = p;
            }
        }
        path[w] = walked;
    }
    return path;
}

std::vector<int> same_floor_revisits(const std::vector<RevisitSegment> &segments, int j, const OdometryConfig &params)
{
    std::vector<std::pair<double, int>> qualifying; // (path between, i)
    for (int i = 0; i < j; i++)
    {
        const double path = segments[j].path_begin - segments[i].path_end;
        if (path < params.loop_closure_min_path_m)
            continue;
        const Eigen::Vector3d d = segments[j].center - segments[i].center;
        if (std::abs(d.z()) > params.loop_closure_max_vertical_offset_m)
            continue;
        if (d.head<2>().norm() > std::min(params.loop_closure_search_radius_m, params.loop_closure_radius_per_path * path))
            continue;
        qualifying.emplace_back(path, i);
    }
    // longest path first; equal paths by the earlier segment (deterministic)
    std::sort(qualifying.begin(), qualifying.end(), [](const auto &a, const auto &b) { return a.first != b.first ? a.first > b.first : a.second < b.second; });
    std::vector<int> out;
    for (const auto &[path, i] : qualifying)
        out.push_back(i);
    return out;
}

// the same-floor revisits of segment j, horizontally nearest first (equal distances in the order of same_floor_revisits)
static std::vector<int> nearest_same_floor_revisits(const std::vector<RevisitSegment> &segments, int j, const std::vector<int> &by_path)
{
    std::vector<int> by_distance = by_path;
    std::stable_sort(by_distance.begin(), by_distance.end(), [&](int a, int b) {
        return (segments[j].center - segments[a].center).head<2>().norm() < (segments[j].center - segments[b].center).head<2>().norm();
    });
    return by_distance;
}

std::vector<RevisitTry> revisit_tries(const std::vector<RevisitSegment> &segments, int j, const OdometryConfig &params)
{
    const std::vector<int> by_path = same_floor_revisits(segments, j, params); // longest path first
    const std::vector<int> by_distance = nearest_same_floor_revisits(segments, j, by_path);
    // the first of an ordered list, then the first at least 3 segments away from it
    const auto two_apart = [](const std::vector<int> &ordered) {
        std::vector<int> out;
        for (const int i : ordered)
            if (out.empty() || std::abs(i - out.front()) >= 3)
            {
                out.push_back(i);
                if (out.size() == 2)
                    break;
            }
        return out;
    };
    std::vector<RevisitTry> tries;
    const auto add = [&](int i, bool near) {
        for (auto &t : tries)
            if (t.i == i)
            {
                (near ? t.near : t.far) = true;
                return;
            }
        RevisitTry t;
        t.i = i;
        (near ? t.near : t.far) = true;
        tries.push_back(t);
    };
    // interleaved (nearest, longest path, second nearest, second longest path), so that a cap below 4 keeps both classes
    const std::vector<int> near = two_apart(by_distance);
    const std::vector<int> far = two_apart(by_path);
    for (size_t k = 0; k < 2; k++)
    {
        if (k < near.size())
            add(near[k], true);
        if (k < far.size())
            add(far[k], false);
    }
    if (static_cast<int>(tries.size()) > std::max(1, params.loop_closure_candidates))
        tries.resize(static_cast<size_t>(std::max(1, params.loop_closure_candidates)));
    return tries;
}

std::vector<LoopClosureEdge> revisit_slots(const std::vector<AcceptedRevisit> &accepted, int edges_per_segment)
{
    const auto best_of = [&](bool want_near, bool want_far) {
        const AcceptedRevisit *best = nullptr;
        for (const auto &a : accepted)
            if ((!want_near || a.near) && (!want_far || a.far) && (!best || a.edge.fitness > best->edge.fitness))
                best = &a;
        return best;
    };
    std::vector<LoopClosureEdge> out;
    const AcceptedRevisit *overall = best_of(false, false);
    if (!overall)
        return out;
    if (edges_per_segment < 2)
        return {overall->edge};
    const AcceptedRevisit *near = best_of(true, false);
    const AcceptedRevisit *far = best_of(false, true);
    if (near && far && near != far && std::abs(near->edge.i - far->edge.i) >= 3)
        return {near->edge, far->edge};
    return {overall->edge};
}

std::vector<LoopClosureSegment> loop_closure_segments(const std::vector<Window> &windows, const OdometryConfig &params)
{
    const int windows_per_segment = std::max(1, params.loop_closure_segment_windows);
    const int n_windows = static_cast<int>(windows.size());
    const std::vector<double> path = path_at_windows(windows);
    std::vector<LoopClosureSegment> segments;
    for (int w0 = 0; w0 < n_windows; w0 += windows_per_segment)
    {
        LoopClosureSegment s;
        s.first_window = w0;
        s.last_window = std::min(n_windows, w0 + windows_per_segment) - 1;
        s.path_begin = path[w0];
        s.path_end = path[std::min(n_windows - 1, s.last_window + 1)];
        s.pose = windows[w0].poses.front();
        s.t_begin = windows[w0].timestamps.front().first;
        s.t_end = windows[s.last_window].timestamps.back().first;
        Eigen::Vector3d sum = Eigen::Vector3d::Zero();
        int count = 0;
        for (int w = s.first_window; w <= s.last_window; w++)
            for (const auto &node : windows[w].poses)
            {
                sum += node.translation();
                count++;
            }
        s.center = count > 0 ? Eigen::Vector3d(sum / count) : s.pose.translation();
        segments.push_back(s);
    }
    return segments;
}

bool loop_try_accepted(const LoopClosureTry &t, const OdometryConfig &params)
{
    if (!t.registered)
        return false;
    // an already aligned revisit (no improvement possible) is a valid constraint as well. Between floors only the shaft is
    // shared: a lower overlap, and a correction no larger than the drift between floors can be
    // between floors the shared region may be a single wall (a facade), which fixes only the direction across it
    return t.cross_floor ? t.overlap_after >= params.loop_closure_cross_floor_min_fitness && t.overlap_after >= t.overlap_before - 0.02 &&
                               t.shift_m <= loop_cross_floor_max_shift_m && t.angle_deg <= params.loop_closure_cross_floor_max_angle_deg &&
                               t.information_ratio >= params.loop_closure_cross_floor_min_information_ratio
                         : t.overlap_after >= params.loop_closure_min_fitness && t.overlap_after >= t.overlap_before - 0.02 &&
                               t.shift_m <= params.loop_closure_max_correction_m + 1.0 && t.angle_deg <= 15.0;
}

std::vector<int> cross_floor_revisits(const std::vector<LoopClosureSegment> &segments, int j, const OdometryConfig &params)
{
    if (!(params.loop_closure_cross_floor_max_vertical_m > params.loop_closure_max_vertical_offset_m))
        return {};
    // segment ranges whose cross-floor pairs are not tried (loop_closure_cross_floor_exclude_segments)
    std::vector<std::pair<int, int>> excluded_ranges;
    {
        std::stringstream list(params.loop_closure_cross_floor_exclude_segments);
        std::string item;
        while (std::getline(list, item, ','))
        {
            int a = 0, b = 0;
            if (std::sscanf(item.c_str(), "%d-%d", &a, &b) == 2)
                excluded_ranges.emplace_back(a, b);
            else if (std::sscanf(item.c_str(), "%d", &a) == 1)
                excluded_ranges.emplace_back(a, a);
        }
    }
    const auto excluded = [&](int segment)
    {
        for (const auto &[a, b] : excluded_ranges)
            if (segment >= a && segment <= b)
                return true;
        return false;
    };
    std::vector<std::pair<double, int>> nearest;
    for (int i = 0; i < j; i++)
    {
        if (segments[j].t_begin - segments[i].t_end < params.loop_closure_cross_floor_min_time_gap_s)
            continue;
        if (excluded(i) || excluded(j))
            continue;
        const Eigen::Vector3d d = segments[j].center - segments[i].center;
        const double dz = std::abs(d.z());
        if (!(dz > params.loop_closure_max_vertical_offset_m && dz <= params.loop_closure_cross_floor_max_vertical_m))
            continue;
        const double dh = d.head<2>().norm();
        if (dh < params.loop_closure_search_radius_m)
            nearest.emplace_back(dh, i);
    }
    std::sort(nearest.begin(), nearest.end());
    std::vector<int> out;
    for (const auto &[dh, i] : nearest)
        out.push_back(i);
    return out;
}

bool loop_window_points(const Window &window, int w, const OdometryConfig &params, PointStore &point_store, std::vector<Eigen::Vector3d> &local,
                        std::vector<int> &node)
{
    local.clear();
    node.clear();
    std::vector<Point3Di> window_points;
    if (!point_store.load(PointSet::WindowIntermediate, w, window_points))
        return false;
    remove_held_out(window_points, params.holdout_block_s);
    const int nodes = static_cast<int>(window.poses.size());
    for (const auto &p : window_points)
    {
        const double r = p.point.norm();
        if (r < params.min_distance_lidar || r > params.max_distance_lidar || p.index_pose < 0 || p.index_pose >= nodes)
            continue;
        local.push_back(p.point);
        node.push_back(p.index_pose);
    }
    return true;
}

LoopSegmentPoints loop_segment_points(const std::vector<Window> &windows, const LoopClosureSegment &s, const OdometryConfig &params,
                                      PointStore &point_store, bool keep_local)
{
    LoopSegmentPoints out;
    std::vector<Eigen::Vector3d> points, local;
    std::vector<int> window, node;
    std::vector<Eigen::Vector3d> window_local;
    std::vector<int> window_node;
    for (int w = s.first_window; w <= s.last_window; w++)
    {
        const auto &tr = windows[w].poses;
        if (!loop_window_points(windows[w], w, params, point_store, window_local, window_node))
            out.unread.push_back(w);
        for (size_t k = 0; k < window_local.size(); k++)
        {
            points.push_back(tr[window_node[k]] * window_local[k]);
            if (keep_local)
                local.push_back(window_local[k]);
            window.push_back(w);
            node.push_back(window_node[k]);
        }
    }
    std::unordered_set<uint64_t> seen;
    std::vector<size_t> kept;
    for (size_t k = 0; k < points.size(); k++)
        if (seen.insert(voxel_key(points[k], 0.1)).second)
            kept.push_back(k);
    out.points = take(points, kept);
    if (keep_local)
        out.local = take(local, kept);
    out.window = take(window, kept);
    out.node = take(node, kept);
    out.first_window = s.first_window;
    out.windows = s.last_window - s.first_window + 1;
    return out;
}

namespace
{
    // seconds since the last call (the first: since it was made)
    class Lap
    {
    public:
        double operator()()
        {
            const auto now = std::chrono::steady_clock::now();
            const double seconds = std::chrono::duration<double>(now - last_).count();
            last_ = now;
            return seconds;
        }

    private:
        std::chrono::steady_clock::time_point last_ = std::chrono::steady_clock::now();
    };

    // the computing time of registrations, by part
    struct RegistrationSeconds
    {
        double rough_search = 0.0;
        double fine_fit = 0.0;
        double rest = 0.0;
    };

    struct TimedTry
    {
        LoopClosureTry registration;
        RegistrationSeconds seconds;
    };

    // step 3 on the points: each pair registered once, kept in the order asked for. With `parallel` the pairs of prepare()
    // are computed at the same time and wait in ready_ until they are asked for; one never asked for is dropped with its
    // group and is in no result
    class PointRegistrations : public LoopClosureRegistrations
    {
    public:
        PointRegistrations(const std::vector<LoopSegmentPoints> &points, const OdometryConfig &params, const std::function<void()> &checkpoint,
                           ParallelExecutor *parallel)
            : points_(points), params_(params), checkpoint_(checkpoint), parallel_(parallel)
        {
        }

        void prepare(const std::vector<LoopPair> &pairs) override
        {
            ready_.clear();
            if (!parallel_ || pairs.empty())
                return;
            if (checkpoint_)
                checkpoint_(); // here, never in the workers: it waits on a pause and throws on a stop
            std::vector<TimedTry> computed(pairs.size());
            parallel_->for_each_index(pairs.size(), [&](std::size_t k) { computed[k] = register_pair(pairs[k].i, pairs[k].j, pairs[k].cross_floor); });
            for (TimedTry &c : computed)
            {
                count_computed(c);
                const LoopClosureTry &t = c.registration;
                const auto key = std::make_tuple(t.i, t.j, t.cross_floor);
                ready_.emplace(key, std::move(c.registration));
            }
        }

        const LoopClosureTry *registration(int i, int j, bool cross_floor) override
        {
            const auto key = std::make_tuple(i, j, cross_floor);
            if (const auto it = index_.find(key); it != index_.end())
                return &tries_[it->second];
            if (const auto it = ready_.find(key); it != ready_.end())
            {
                tries_.push_back(std::move(it->second));
                ready_.erase(it);
            }
            else
            {
                if (checkpoint_)
                    checkpoint_();
                TimedTry c = register_pair(i, j, cross_floor);
                count_computed(c);
                tries_.push_back(std::move(c.registration));
            }
            index_[key] = tries_.size() - 1;
            return &tries_.back();
        }
        bool has(int i, int j, bool cross_floor) const { return index_.count(std::make_tuple(i, j, cross_floor)) > 0; }
        // the registrations of segment j of one kind so far
        int count(int j, bool cross_floor) const
        {
            int n = 0;
            for (const auto &t : tries_)
                n += t.j == j && t.cross_floor == cross_floor;
            return n;
        }
        const std::deque<LoopClosureTry> &tries() const { return tries_; }
        // of every registration computed, also those not asked for
        std::size_t computed() const { return computed_; }
        const RegistrationSeconds &seconds() const { return seconds_; }

    private:
        void count_computed(const TimedTry &c)
        {
            computed_++;
            seconds_.rough_search += c.seconds.rough_search;
            seconds_.fine_fit += c.seconds.fine_fit;
            seconds_.rest += c.seconds.rest;
        }

        // reads the segments' points and the settings only: several run at the same time
        TimedTry register_pair(int i, int j, bool cross_floor) const
        {
            Lap lap;
            TimedTry timed;
            LoopClosureTry &t = timed.registration;
            t.i = i;
            t.j = j;
            t.cross_floor = cross_floor;
            // target: the earlier segment with its neighbours
            std::vector<Eigen::Vector3d> target;
            for (int k = std::max(0, i - 1); k <= std::min(j - 1, i + 1); k++)
                target.insert(target.end(), points_[k].points.begin(), points_[k].points.end());
            std::vector<Eigen::Vector3d> source = points_[j].points;
            std::vector<int> source_window = points_[j].window;
            if (cross_floor)
            {
                // only what both floors see (the shaft): the rest of each segment is ground the other never saw
                const std::vector<Eigen::Vector3d> shared_target = crop_to_shared_footprint(target, source, 0.5);
                const std::vector<size_t> shared_source = shared_footprint(source, target, 0.5);
                source = take(source, shared_source);
                source_window = take(source_window, shared_source);
                target = shared_target;
            }
            // the source points' slots in window_information: their window within segment j
            for (int &w : source_window)
                w -= points_[j].first_window;
            if (source.size() < 500 || target.size() < 500)
            {
                timed.seconds.rest = lap();
                return timed;
            }
            t.registered = true;

            const auto fitness_grid = voxel_set(target, 0.2);
            t.overlap_before = overlap(source, Eigen::Affine3d::Identity(), fitness_grid, 0.2);
            timed.seconds.rest = lap();
            Eigen::Affine3d T = coarse_search(source, target, cross_floor ? params_.loop_closure_cross_floor_search_m : params_.loop_closure_max_correction_m);
            timed.seconds.rough_search = lap();
            t.window_information.assign(static_cast<size_t>(points_[j].windows), Eigen::Matrix3d::Zero());
            T = ndt_refine(source, target, T, params_.use_exact_ndt_bucket_statistics, &t.information, &source_window, &t.window_information);
            timed.seconds.fine_fit = lap();
            t.overlap_after = overlap(source, T, fitness_grid, 0.2);
            // how far the correction moves the segment: its centre's movement (T's translation would also contain the
            // rotation about the world origin, growing with the distance from the start)
            Eigen::Vector3d centre = Eigen::Vector3d::Zero();
            for (const auto &p : source)
                centre += p;
            centre /= static_cast<double>(source.size());
            t.centre = centre;
            t.correction = T;
            t.shift_m = (T * centre - centre).norm();
            t.angle_deg = Eigen::AngleAxisd(T.linear()).angle() / DEG;
            if (cross_floor)
                t.information_ratio = information_ratio(target, 0.2);
            timed.seconds.rest += lap();
            return timed;
        }

        const std::vector<LoopSegmentPoints> &points_;
        const OdometryConfig &params_;
        const std::function<void()> &checkpoint_;
        ParallelExecutor *parallel_;
        std::deque<LoopClosureTry> tries_; // a deque: the pointers handed out stay valid while it grows
        std::map<std::tuple<int, int, bool>, size_t> index_;
        std::map<std::tuple<int, int, bool>, LoopClosureTry> ready_; // the group computed ahead, less what was asked for
        std::size_t computed_ = 0;
        RegistrationSeconds seconds_;
    };

    // the registrations' computing time is summed over the cores, so it can be longer than the search. Without what a loop
    // closure capture costs (its extra registrations and its file)
    void log_loop_closure_times(double reading_s, double search_s, double after_s, const PointRegistrations &registrations, Logger &logger)
    {
        if (registrations.computed() == 0)
            return;
        const RegistrationSeconds &s = registrations.seconds();
        log_info(logger) << "loop closure times: reading the points " << std::fixed << std::setprecision(1) << reading_s << " s, search " << search_s
                         << " s, after the search " << after_s << " s; " << registrations.tries().size() << " registrations asked for, "
                         << registrations.computed() - registrations.tries().size() << " more computed ahead; computing time summed over the cores: rough search "
                         << s.rough_search << " s, fine fit " << s.fine_fit << " s, rest " << s.rest << " s";
    }

    // capture_loop_closure_max_tries: per segment and kind, the qualifying candidates not yet registered (nearest first)
    // until that many registrations exist; for replays with rules that would ask for them. Returns how many were added.
    int register_for_capture(const std::vector<LoopClosureSegment> &segments, PointRegistrations &registrations, const OdometryConfig &params)
    {
        const int cap = params.capture_loop_closure_max_tries;
        int added = 0;
        std::vector<RevisitSegment> revisit_segments;
        for (const auto &s : segments)
            revisit_segments.push_back({s.center, s.path_begin, s.path_end});
        for (int j = 0; j < static_cast<int>(segments.size()); j++)
            for (const bool cross_floor : {false, true})
            {
                const std::vector<int> qualifying =
                    cross_floor ? cross_floor_revisits(segments, j, params)
                                : nearest_same_floor_revisits(revisit_segments, j, same_floor_revisits(revisit_segments, j, params));
                int have = registrations.count(j, cross_floor);
                for (const int i : qualifying)
                {
                    if (have >= cap)
                        break;
                    if (registrations.has(i, j, cross_floor))
                        continue;
                    registrations.registration(i, j, cross_floor);
                    have++;
                    added++;
                }
            }
        return added;
    }

    // one message for all of them, the windows counted from 1 as in the odometry's messages
    void warn_unread_windows(const std::vector<LoopSegmentPoints> &segments, Logger &logger)
    {
        std::string names;
        int count = 0;
        for (const LoopSegmentPoints &s : segments)
            for (const int w : s.unread)
                names += (count++ ? ", " : "") + std::to_string(w + 1);
        if (count > 0)
            log_warning(logger) << "loop closure: the points of " << count << " window(s) can't be read again, their segments are compared without them: window "
                                << names;
    }
} // namespace

int run_loop_closure(std::vector<Window> &windows, const OdometryConfig &params, PointStore &point_store, Logger &logger,
                     LoopClosureCaptureSink *capture, LoopClosureReport *report, const std::function<void()> &checkpoint,
                     ParallelExecutor *parallel)
{
    Lap lap;
    const std::vector<LoopClosureSegment> segments = loop_closure_segments(windows, params);
    // 1. the segments' world points (the only step besides the registrations that reads points)
    // (none with too few windows: close_loops then registers nothing)
    const bool enough_windows = static_cast<int>(windows.size()) >= 2 * std::max(1, params.loop_closure_segment_windows);
    // (with the fine-time step also in their nodes' frames: its reference)
    std::vector<LoopSegmentPoints> points;
    if (enough_windows)
        for (const auto &s : segments)
        {
            if (checkpoint)
                checkpoint();
            points.push_back(loop_segment_points(windows, s, params, point_store, params.loop_closure_fine_time_placement));
        }
    warn_unread_windows(points, logger);
    PointRegistrations registrations(points, params, checkpoint, parallel);
    PointFineTimeScores fine_time(points, segments, point_store, params);

    LoopClosureCapture captured;
    if (capture)
        captured.windows = windows;
    LoopClosureReport local;
    LoopClosureReport &rep = report ? *report : local;
    const double reading_s = lap();
    const int loops = close_loops(windows, segments, registrations, params, logger, &rep, &fine_time);
    log_loop_closure_times(reading_s, rep.search_s, lap() - rep.search_s, registrations, logger);
    if (!capture)
        return loops;

    const size_t requested = registrations.tries().size();
    const int extra = params.capture_loop_closure_max_tries > 0 && enough_windows ? register_for_capture(segments, registrations, params) : 0;
    captured.segments = segments;
    for (size_t k = 0; k < registrations.tries().size(); k++)
    {
        const LoopClosureTry &t = registrations.tries()[k];
        captured.tries.push_back({t, loop_try_accepted(t, params), k < requested});
    }
    for (const auto &w : windows)
        captured.result_poses.push_back(w.poses);
    captured.loops = loops;
    captured.fine_time = fine_time.captured();
    if (rep.protected_ranges)
    {
        captured.protected_windows.emplace();
        for (const PassageProtectedRange &p : *rep.protected_ranges)
            captured.protected_windows->emplace_back(p.first_window, p.last_window);
    }
    std::string why;
    if (capture->write(captured, why))
        log_info(logger) << "loop closure capture: " << captured.segments.size() << " segments, " << captured.tries.size() << " registrations ("
                         << extra << " only for the capture), written";
    else
        log_error(logger) << "loop closure capture not written: " << why;
    return loops;
}
