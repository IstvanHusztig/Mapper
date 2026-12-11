#include "window_solve_snapshot.h"
#include "accelerometer_term.h"
#include "angle_units.h"
#include "window_equations.h"
#include <transformations.h>

#include <Eigen/SparseCholesky>
#include <cmath>

namespace
{
    constexpr double kTurnLimitDeg = 87.0; // as the per-term table's turn

    // T (snapshot unknowns -> solver unknowns): identity, with J_k^-1 on each node's rotation block
    Eigen::SparseMatrix<double> to_solver_unknowns(const std::vector<Eigen::Matrix3d> &inverse_jacobian, int n)
    {
        std::vector<Eigen::Triplet<double>> t;
        t.reserve(n + 6 * inverse_jacobian.size());
        const int n_pose = 6 * static_cast<int>(inverse_jacobian.size());
        for (int k = 0; k < static_cast<int>(inverse_jacobian.size()); k++)
        {
            for (int r = 0; r < 3; r++)
                t.emplace_back(6 * k + r, 6 * k + r, 1.0);
            for (int r = 0; r < 3; r++)
                for (int c = 0; c < 3; c++)
                    t.emplace_back(6 * k + 3 + r, 6 * k + 3 + c, inverse_jacobian[k](r, c));
        }
        for (int i = n_pose; i < n; i++)
            t.emplace_back(i, i, 1.0);
        Eigen::SparseMatrix<double> T(n, n);
        T.setFromTriplets(t.begin(), t.end());
        return T;
    }

    std::vector<SolveColumn> snapshot_columns(const WindowUnknowns &u)
    {
        std::vector<SolveColumn> c;
        c.reserve(u.n_params);
        static const char *node_kinds[6] = {"x", "y", "z", "rx", "ry", "rz"};
        for (int k = 0; k < u.n_nodes; k++)
            for (const char *kind : node_kinds)
                c.push_back({kind, k});
        if (u.estimate_bias)
            for (const char *kind : {"bias_x", "bias_y", "bias_z"})
                c.push_back({kind, -1});
        if (u.acc_term)
            for (const char *kind : {"offset_x", "offset_y", "offset_z", "v_start_x", "v_start_y", "v_start_z", "v_end_x", "v_end_y", "v_end_z"})
                c.push_back({kind, -1});
        return c;
    }
}

WindowSolveSnapshot window_solve_snapshot(const WindowTermInputs &in, double time_origin_s)
{
    WindowSolveSnapshot s;
    const WindowUnknowns &u = in.noise.unknowns;
    const Window &window = in.window;
    const int n = u.n_params;

    std::vector<Eigen::Matrix3d> inverse_jacobian(u.n_nodes), jacobian(u.n_nodes);
    for (int k = 0; k < u.n_nodes; k++)
    {
        const TaitBryanPose p = pose_tait_bryan_from_affine_matrix(window.poses[k]);
        if (std::abs(p.fi) * RAD_TO_DEG > kTurnLimitDeg)
        {
            s.failure = "node " + std::to_string(k) + " within 3 deg of fi = +-90 deg: the rotation unknowns can't be turned into world rotations";
            return s;
        }
        jacobian[k] = tait_bryan_rotation_jacobian(window.poses[k]);
        inverse_jacobian[k] = jacobian[k].inverse();
    }
    const Eigen::SparseMatrix<double> T = to_solver_unknowns(inverse_jacobian, n);
    const Eigen::SparseMatrix<double> Tt = T.transpose();

    // the table's own terms, with their equations (the table itself is computed as without the visitor)
    Eigen::SparseMatrix<double> N_solver(n, n);
    Eigen::VectorXd g_solver = Eigen::VectorXd::Zero(n);
    const TermSourceVisitor visit = [&](const std::string &name, const WindowEquations &e)
    {
        const Eigen::SparseMatrix<double> H = e.matrix.to_sparse();
        const Eigen::VectorXd b = e.rhs.col(0);
        N_solver += H;
        g_solver += b;
        SolveSource src;
        src.name = name;
        src.normal = Tt * H * T;
        src.normal.prune(0.0);
        src.gradient = Tt * b;
        s.sources.push_back(std::move(src));
    };
    const WindowTermTable table = window_term_table(in, &visit);
    if (!table.failure.empty())
    {
        s.failure = "the per-term table failed: " + table.failure;
        s.sources.clear();
        return s;
    }
    s.along = table.directions[0];
    s.turn_defined = table.turn_defined;
    s.lm_factor = in.lm_factor;

    // the undamped and the damped step, in the solver's unknowns, then turned into the snapshot's: x = T^-1 delta
    Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> undamped(N_solver);
    Eigen::SparseMatrix<double> damping(n, n);
    {
        std::vector<Eigen::Triplet<double>> d;
        for (int k = 0; k < u.n_pose_params; k++)
            d.emplace_back(k, k, in.lm_factor);
        damping.setFromTriplets(d.begin(), d.end());
    }
    Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> damped(Eigen::SparseMatrix<double>(N_solver + damping));
    if (undamped.info() != Eigen::Success || damped.info() != Eigen::Success)
    {
        s.failure = "the window's normal matrix could not be factorized";
        s.sources.clear();
        return s;
    }
    const Eigen::VectorXd delta_solved = undamped.solve(g_solver);
    const Eigen::VectorXd delta_applied = damped.solve(g_solver);
    const auto to_snapshot = [&](const Eigen::VectorXd &delta)
    {
        Eigen::VectorXd x = delta;
        for (int k = 0; k < u.n_nodes; k++)
            x.segment<3>(6 * k + 3) = jacobian[k] * delta.segment<3>(6 * k + 3);
        return x;
    };
    s.solved = to_snapshot(delta_solved);
    s.applied = to_snapshot(delta_applied);
    s.damping_factor = Eigen::VectorXd::Ones(n);
    for (int i = 0; i < n; i++)
        if (s.solved(i) != 0.0)
            s.damping_factor(i) = s.applied(i) / s.solved(i);

    bool turn_defined = true;
    for (const Eigen::VectorXd &m : window_motion_vectors(window, u, table.directions, turn_defined))
        s.motions.push_back(to_snapshot(m));

    s.columns = snapshot_columns(u);
    s.times.resize(u.n_nodes);
    for (int k = 0; k < u.n_nodes; k++)
        s.times[k] = (u.have_dt ? window.timestamps[k].first : 0.0) - time_origin_s;
    return s;
}
