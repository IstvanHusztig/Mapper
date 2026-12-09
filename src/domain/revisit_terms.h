#pragma once

// The revisit fit's terms (change passage-fit-stage, design D1, D4): a port of tools/revisit_fit.py's rows of every
// source of one update: the pairs (pair_rows), the gyro with its bias knots and rests (gyro_products, gyro_rows,
// bias_rows, gyro_rests, bias_walk, rotation_against_gyro), the accelerometer windows with their correlation
// (force_frame, force_window, force_rows, force_covariance, whitened_force_rows), the stations along, the other priors
// and the gauge (prior_rows), the start's prior (stay_matrix, stay_along_sigma), the time-shift guard
// (time_shift_guard) and the motion reading (motion_reading). Same constants, same rules.
//
// The rows are not kept (design D4): each source sums its rows' products straight into its normal equations, in 6 x 6
// blocks of the unknowns, chunk by chunk in a fixed order, so the sums do not depend on the number of threads.

#include "revisit_pairs.h"
#include "revisit_patches.h"

#include <Eigen/Dense>
#include <Eigen/Sparse>

#include <cstdint>
#include <optional>
#include <unordered_map>
#include <utility>
#include <vector>

// ---- rotations (rot_exp, rot_log, skew, left_jacobian) -------------------------------------------------------------
Eigen::Matrix3d revisit_rot_exp(const Eigen::Vector3d &v);
Eigen::Vector3d revisit_rot_log(const Eigen::Matrix3d &R);
Eigen::Matrix3d revisit_skew(const Eigen::Vector3d &v);
Eigen::Matrix3d revisit_left_jacobian(const Eigen::Vector3d &v, bool inverse);

// ---- the normal equations of one source --------------------------------------------------------------------------
// sum over rows of w (r + J delta)^2: N = sum w J^T J (in 6 x 6 blocks of the unknowns), g = -sum w J^T r, cost = sum w r^2
class RevisitNormal
{
public:
    explicit RevisitNormal(int n = 0) : n_(n), g_(Eigen::VectorXd::Zero(n)) {}
    int n() const { return n_; }
    // one row: its columns (repeats allowed: they add), values, residual and weight
    void add(const int *cols, const double *vals, int m, double r, double w);
    void add(const std::vector<int> &cols, const std::vector<double> &vals, double r, double w)
    {
        add(cols.data(), vals.data(), static_cast<int>(cols.size()), r, w);
    }
    // a symmetric matrix block straight into N (the start's prior), at rows and columns `at`
    void add_block(int at, const Eigen::Matrix3d &M);
    // `other` added after what this holds (the chunks' order)
    void merge(const RevisitNormal &other);
    double cost() const { return cost_; }
    const Eigen::VectorXd &gradient() const { return g_; }
    void set_gradient(const Eigen::VectorXd &g) { g_ = g; }
    void set_cost(double c) { cost_ = c; }
    Eigen::MatrixXd dense() const;
    Eigen::SparseMatrix<double> sparse() const;
    std::size_t blocks() const { return blocks_.size(); }
    // the 6 x 6 block of rows bi, columns bj (zero where nothing was added)
    Eigen::Matrix<double, 6, 6> block_at(int bi, int bj) const;
    // N x
    Eigen::VectorXd times(const Eigen::VectorXd &x) const;

private:
    using Block = Eigen::Matrix<double, 6, 6>;
    int n_ = 0;
    std::unordered_map<std::uint64_t, Block> blocks_; // key: row block << 32 | column block
    Eigen::VectorXd g_;
    double cost_ = 0.0;
    Block &block(int bi, int bj);
};

// ---- inputs ---------------------------------------------------------------------------------------------------------
// the trajectory: every node's time, attitude and place (the start, or the start with the correction)
struct RevisitTrack
{
    std::vector<double> t;
    std::vector<Eigen::Matrix3d> R;
    std::vector<Eigen::Vector3d> p;
};

// the recording's IMU on the nodes' clock (Inertial and imu_index of the Python): per node the gyro sample of the
// interval that ends at it and the accelerometer sample of the interval that starts at it
struct RevisitRest
{
    double t = 0.0;                               // the rest's middle [s]
    Eigen::Vector3d mean = Eigen::Vector3d::Zero(); // the mean gyro there [rad/s]
    double length = 0.0;                          // [s]
};

struct RevisitInertial
{
    std::vector<Eigen::Vector3d> gyro, acc;       // per node
    std::vector<std::pair<double, double>> still; // where the walker stands (the gauge's candidates)
    Eigen::Vector3d bias = Eigen::Vector3d::Zero(); // the gyro bias's start value where no rest is read [rad/s]
    std::vector<RevisitRest> rests;
    bool force = true;                            // the accelerometer term (false: the time stamps failed the guard)
    double unit = 1.0;                            // m/s2 per unit of acc (GRAVITY over the size at rest)
};

// the IMU samples themselves (for the rests and the time-shift guard): times on the nodes' clock and unix [s]
struct RevisitImu
{
    std::vector<double> t, unix_s;
    std::vector<Eigen::Vector3d> gyro, acc;
};

inline constexpr double REVISIT_GRAVITY = 9.80665;

// rest_size: the median size of the specific force in the quietest twentieth of the blocks of 250 samples
double revisit_rest_size(const std::vector<Eigen::Vector3d> &acc);
// gyro_rests: blocks of 1 s with a quiet gyro, a steady force and a trajectory turning less than rest_turn_deg, at
// least rest_min_s in a row
std::vector<RevisitRest> revisit_gyro_rests(const RevisitImu &imu, const RevisitTrack &track, const RevisitRule &rule);
// bias_walk: per axis the change between the first and the last rest over the root of their time apart, at least
// bias_rw_deg_s_sqrt_s [rad/s/sqrt(s)]
Eigen::Vector3d revisit_bias_walk(const std::vector<RevisitRest> &rests, const RevisitRule &rule);
// rotation_against_gyro's constant rate [rad/s] (the start's rate against the gyro; its negative is the bias's start
// value); nullopt without a span
std::optional<Eigen::Vector3d> revisit_rate_against_gyro(const RevisitTrack &track, const std::vector<Eigen::Vector3d> &node_gyro,
                                                         const std::vector<std::pair<double, double>> &ranges, const RevisitRule &rule);
// time_shift_guard: the shift [ms] of the least horizontal mismatch over short windows; nullopt when the curve does not
// turn inside the shifts. `node_unix_s`: the nodes' unix times
std::optional<double> revisit_time_shift_guard(const RevisitTrack &track, const std::vector<double> &node_unix_s, const RevisitImu &imu,
                                               const std::vector<std::pair<double, double>> &ranges, const RevisitRule &rule);

// BiasKnots: the gyro bias on knots evenly spaced at most `step` apart over [t0, t1], linear between, constant beyond
struct RevisitBiasKnots
{
    std::vector<double> time;
    int B() const { return static_cast<int>(time.size()); }
    struct At
    {
        int m0 = 0, m1 = 1;
        double g = 0.0;
    };
    At weights(double t) const;
    Eigen::Vector3d at(const std::vector<Eigen::Vector3d> &values, double t) const;
};
RevisitBiasKnots revisit_bias_knots(double t0, double t1, double step);

// the stations along (Along of the Python, with its stretches: the chain always names them)
struct RevisitAlongStretch
{
    int number = 0;
    double t0 = 0.0, t1 = 0.0;
    Eigen::Vector3d direction = Eigen::Vector3d::UnitX();
    double turn_deg = 0.0; // the start's turn against the stations' trajectory at the stretch's first node (logged)
    std::size_t views = 0; // its station views: the next `views` entries of RevisitAlong's t, sigma and view_direction
};
struct RevisitAlong
{
    Eigen::Vector3d direction = Eigen::Vector3d::UnitX();
    std::vector<double> t, sigma;          // station views
    std::vector<double> all_t, all_sigma;  // every placement view
    std::vector<Eigen::Vector3d> view_direction; // per station view; empty: `direction`
    std::vector<RevisitAlongStretch> stretches;
};
// knot_directions: the direction along at each time (that of the stretch it lies in, else of the nearest in time)
std::vector<Eigen::Vector3d> revisit_knot_directions(const std::vector<double> &times, const RevisitAlong &along);

// the unknowns: per knot rotation (3) and translation (3); per bias knot 3; the accelerometer offset 3
struct RevisitLayout
{
    int K = 0, B = 0;
    bool with_force = false;
    int col_b() const { return 6 * K; }
    int col_o() const { return 6 * K + 3 * B; }
    int n() const { return col_o() + (with_force ? 3 : 0); }
};

// corrected: per node inside the ranges R' = Exp(theta(t)) R, p' = p + u(t), linear between knots
RevisitTrack revisit_corrected(const RevisitTrack &start, const RevisitKnots &knots, const std::vector<Eigen::Vector3d> &theta,
                               const std::vector<Eigen::Vector3d> &u, const std::vector<std::pair<double, double>> &ranges);

// ---- the sources --------------------------------------------------------------------------------------------------
// the pairs: r = n . (c_b - c_a); a patch moves with its knots, dc = du + dtheta x (c - sensor), each knot only in the
// motions the pairs hold there. Chunks of `chunk` pairs through `parallel`, merged in their order. `only`: the pairs of
// one class (the term table's), or all.
RevisitNormal revisit_pair_rows(const RevisitPatches &P, const RevisitPairs &pr, const RevisitKnots &knots, const RevisitHeld &held, int n_unknown,
                                const RevisitParallelFor &parallel, std::optional<RevisitPairClass> only = std::nullopt,
                                std::size_t chunk = 20000);

// one knot interval q -> q + 1 of the gyro term: G the gyro's rotation over it (bias removed), its residual
// e = Log(G^T R_q^T R_{q+1}) and its columns. The bias columns are the exact derivative (change passage-fit-three-flaws,
// design D1): with G = E_1 ... E_n, E_k = Exp((w_k - b_k) dt_k), b_k = sum_m c_km beta_m,
//     de / d beta_m = J_l^-1(e) sum_k c_km (E_{k+1} ... E_n)^T J_r((w_k - b_k) dt_k) dt_k,
// in one backward pass over the interval's steps. The knots' columns (rotations moved from the left, Exp(d) R), exact
// too: de / d theta_{q+1} = J_r^-1(e) R_{q+1}^T = J_l^-1(e) G^T R_q^T, and its negative for knot q.
struct RevisitGyroInterval
{
    Eigen::Vector3d e = Eigen::Vector3d::Zero();
    double T = 0.0, angle = 0.0;                        // the interval's length [s] and G's angle [rad]
    Eigen::Matrix3d knot = Eigen::Matrix3d::Identity(); // de / d theta_{q+1} (knot q: its negative)
    int first_bias = 0;                               // the bias knot of bias[0]
    std::vector<Eigen::Matrix3d> bias;                // de / d beta_m, m = first_bias, first_bias + 1, ...
};
// -> nothing where the interval is no measurement (knot q has no next knot in its chain, or the interval spans a gap)
std::optional<RevisitGyroInterval> revisit_gyro_interval(const RevisitTrack &start, const RevisitKnots &knots, int q,
                                                         const std::vector<Eigen::Vector3d> &theta, const RevisitBiasKnots &bk,
                                                         const std::vector<Eigen::Vector3d> &bias, const RevisitInertial &inertial);
// the gyro between knots (bias drifting on the bias knots), the rows of revisit_gyro_interval; -> the largest residual [deg]
double revisit_gyro_rows(RevisitNormal &rows, const RevisitTrack &start, const RevisitKnots &knots, const std::vector<Eigen::Vector3d> &theta,
                         const RevisitBiasKnots &bk, const std::vector<Eigen::Vector3d> &bias, const RevisitInertial &inertial, const RevisitRule &rule,
                         int col_b);
// the bias knots tied by the random walk, and to the rests (without a rest: the first knot to the start value)
void revisit_bias_rows(RevisitNormal &rows, const RevisitBiasKnots &bk, const std::vector<Eigen::Vector3d> &bias, const Eigen::Vector3d &bias0,
                       const RevisitInertial &inertial, const Eigen::Vector3d &rw, const RevisitRule &rule, int col_b);

// the accelerometer windows (whitened by their correlation) at `pose`; rows null: the residuals only. -> the windows'
// centres and residuals [m/s2] before the step
struct RevisitForceRead
{
    std::vector<double> centres;
    std::vector<Eigen::Vector3d> residuals;
};
RevisitForceRead revisit_force_rows(RevisitNormal *rows, const RevisitTrack &start, const RevisitTrack &pose, const RevisitKnots &knots,
                                    const std::vector<std::pair<double, double>> &ranges, const Eigen::Vector3d &offset,
                                    const RevisitInertial &inertial, const RevisitRule &rule, int col_o, const std::vector<Eigen::Vector3d> *theta);
// force_covariance of a run of windows (the stated variances, and the kernels' correlation scaled by the shared part)
struct RevisitForceWindow
{
    std::size_t i = 0, k = 0;  // sample range [i, k)
    std::vector<double> c;     // the kernel over it
    double var = 0.0;
};
Eigen::MatrixXd revisit_force_covariance(const std::vector<RevisitForceWindow> &run, const std::vector<double> &dt, double independent);

// prior_rows: the translation's random walk, the walker's acceleration along and the stations (into `stations`), the
// rotation's step without the gyro, the offset about zero (into `accel`), the gauge
void revisit_prior_rows(RevisitNormal &rows, RevisitNormal &stations, RevisitNormal &accel, const RevisitKnots &knots,
                        const std::vector<Eigen::Vector3d> &theta, const std::vector<Eigen::Vector3d> &u, const RevisitAlong *along, int gauge,
                        bool with_gyro, bool with_force, const Eigen::Vector3d &offset, const RevisitRule &rule, int col_o);

// stay_along_sigma and stay_matrix: the start's prior per knot in the motions the pairs do not hold
std::vector<double> revisit_stay_along_sigma(const RevisitKnots &knots, const RevisitAlong *along, const RevisitRule &rule);
RevisitNormal revisit_stay_matrix(const RevisitHeld &held, int K, int n_unknown, const RevisitRule &rule, const std::vector<double> *along_sigma,
                                  const std::vector<Eigen::Vector3d> *direction);

// motion_reading: the largest speed over a knot interval, the largest accelerometer mismatch at the windows' centres and
// midway between two (NaN without the term), each with its time
struct RevisitMotionReading
{
    double speed_mps, speed_t, centre_mps2, centre_t, midway_mps2, midway_t;
};
RevisitMotionReading revisit_motion_reading(const RevisitTrack &start, const RevisitTrack &pose, const RevisitKnots &knots,
                                            const std::vector<std::pair<double, double>> &ranges, const Eigen::Vector3d *offset,
                                            const RevisitInertial *inertial, const RevisitRule &rule);
