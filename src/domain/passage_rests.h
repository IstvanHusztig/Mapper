#pragma once

// The gyro bias taken from the rests at the start and the end of a recording (change passage-fit-stage, design D3;
// setting [gyro_bias_estimation] gyro_bias_from_rests). A port of tools/passage_chain.py's `rests` and `imu` steps
// (still_seconds, find_rests, corrected_gyro): the same rule, the same constants, the same time base.
//
// Times are seconds from the first IMU sample. The rests are found on the gyro as the recording holds it, before
// `gyro_scale_*` (the chain reads the raw file): a stored value is divided by its axis's scale first. The bias is
// subtracted in those units and the result scaled again, so the stored samples are those of a recording copy whose gyro
// column lost the bias, read with the same scale.

#include "imu_sample.h"
#include "run_reporting.h"

#include <Eigen/Dense>

#include <optional>
#include <string>
#include <vector>

// tools/passage_chain.py's constants (REST_GYRO_DEG_S, REST_FORCE_SHARE, REST_MIN_S, REST_EDGE_S, the block of
// still_seconds and its 10 samples at least)
struct RestRule
{
    double block_s = 1.0;
    int min_block_samples = 10;
    double gyro_scatter_deg_s = 2.0; // per axis, population standard deviation within a block
    double force_share = 0.025;      // standard deviation of the force's size against its median within a block
    double min_s = 4.0;              // a rest's length at least
    double edge_s = 3.0;             // a start rest begins within this of the first sample, an end rest ends within it of the last
};

// One block of still_seconds: [t0, t1) in seconds from the first sample
struct StillBlock
{
    double t0 = 0.0;
    double t1 = 0.0;
    bool still = false;
};

// A rest: [t0, t1] (block edges, seconds from the first sample) and the mean of the gyro samples with t0 <= t <= t1
// [rad/s, before gyro_scale]
struct GyroRest
{
    double t0 = 0.0;
    double t1 = 0.0;
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
};

struct RestsFound
{
    std::optional<GyroRest> start;
    std::optional<GyroRest> end;
    std::vector<StillBlock> blocks;
    std::vector<std::pair<double, double>> runs; // runs of still blocks, in time order
    double still_seconds = 0.0;                  // the still blocks' length together
    std::string failure;                         // empty when at least one rest was found and the two do not overlap
};

// The blocks of still_seconds. `t` = seconds from the first sample, `gyro` before gyro_scale [rad/s], `acc` [g].
std::vector<StillBlock> still_blocks(const std::vector<double> &t, const std::vector<Eigen::Vector3d> &gyro,
                                     const std::vector<Eigen::Vector3d> &acc, const RestRule &rule = RestRule{});

// find_rests with the rests' means: the longest run of still blocks of at least min_s that begins within edge_s of the
// first sample (start) and the longest that ends within edge_s of the last (end; the first of equal length). Fails
// when neither exists, when the two overlap (one run over the whole recording counts as both), or without samples.
RestsFound find_gyro_rests(const Imu &imu, const Eigen::Vector3d &gyro_scale, const RestRule &rule = RestRule{});

// corrected_gyro: the bias at time t [s from the first sample, rad/s before gyro_scale]: the rests' means, linear
// between their middles and constant outside; with one rest its mean
Eigen::Vector3d rest_gyro_bias_at(const RestsFound &rests, double t);

// The load's step with gyro_bias_from_rests: finds the rests, logs each rest's times and mean (and, with one rest, that
// a drift of the bias during the walk is not followed), and subtracts the bias from every gyro sample. Returns false
// (the samples untouched, the reason logged as an error naming the setting) when no rest is found.
bool remove_gyro_bias_from_rests(Imu &imu, const Eigen::Vector3d &gyro_scale, Logger &logger, const RestRule &rule = RestRule{});
