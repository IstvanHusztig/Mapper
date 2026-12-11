#pragma once

// The solve snapshot of one window state (OpenSpec change per-term-probes, design D1, D4; probe_snapshot_*): the linear
// problem the window's Levenberg-Marquardt step solves at that state, split by source, for the Python probes
// (tools/term_probes.py run). Built from the per-term table's own term equations (window_term_table.h, its rows with
// in_total), so the sources are exactly the table's; on const inputs: computing it changes nothing the optimization reads.
//
// The unknowns are written in the probes' frame (tools/probe_lib.py, Column): per node the world translation [m] and the
// world rotation vector [rad] (x y z rx ry rz), then the extra unknowns of the window (gyro bias [rad/s], acceleration
// offset [m/s^2], start and end velocity [m/s]). The solver's own rotation unknowns are Tait-Bryan angle increments
// delta; with J_k the node's rotation Jacobian (omega = J_k delta, tait_bryan_rotation_jacobian) every matrix is turned
// as T^T N T and every vector as T^T g, T = diag(I, J_k^-1 per node, I): the solves are the same, in other coordinates.

#include "window_term_table.h"

#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <string>
#include <vector>

// one column of the snapshot: kind as in tools/probe_lib.py (x y z rx ry rz with node; bias_x.., offset_x.., v_start_x..,
// v_end_x.. without)
struct SolveColumn
{
    std::string kind;
    int node = -1;
};

struct SolveSource
{
    std::string name;
    Eigen::SparseMatrix<double> normal; // n x n, symmetric (both triangles)
    Eigen::VectorXd gradient;           // n: the right-hand side (the step is normal^-1 gradient)
};

struct WindowSolveSnapshot
{
    std::string failure;                // not empty: not computed (then nothing else is valid)
    std::vector<double> times;          // per node [s], the caller's time origin
    Eigen::Vector3d along = Eigen::Vector3d::UnitX(); // the table's travel direction (horizontal), the same for every node
    std::vector<SolveColumn> columns;
    std::vector<SolveSource> sources;   // the solve's terms, in the table's order; their sum is the solve's matrix
    Eigen::VectorXd solved;             // the undamped step, sum(normal)^-1 sum(gradient)
    // the damped step at this state (lm_factor on the pose unknowns), as the solver solves it; the solver may still refuse
    // nodes of it (the big-jump guard) or reject it (the step check), which the snapshot does not show
    Eigen::VectorXd applied;
    // applied / solved per column (1 where solved is 0), so that applied = solved * factor holds exactly. Only that: the
    // damping acts on the poses, and an extra unknown (bias, offset, velocity) follows through its coupling, so its factor
    // can be negative or above 1; at a converged result solved is near 0 and the factor is a ratio of small numbers.
    // Read what the damping took as solved - applied, not as 1 - factor.
    Eigen::VectorXd damping_factor;
    double lm_factor = 0.0;
    bool turn_defined = true;           // false: the turn motions are zero (a node within 3 deg of fi = +-90 deg)
    std::vector<Eigen::VectorXd> motions; // the table's 12 motion vectors (window_motion_vectors), in the snapshot's unknowns
};

// the snapshot at the state `inputs` describes; time_origin_s: subtracted from the node times. A node within 3 deg of
// fi = +-90 deg (the rotation Jacobian has no usable inverse) or a failed table gives `failure`.
WindowSolveSnapshot window_solve_snapshot(const WindowTermInputs &inputs, double time_origin_s);
