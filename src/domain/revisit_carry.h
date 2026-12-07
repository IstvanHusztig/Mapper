#pragma once

// The carry (change passage-fit-stage, design D1, task 5.7): a port of tools/revisit_fit.py's corrected_nodes,
// carry_outside, carry_with_handle and written_pose. The walk beyond a fitted range moves rigidly with the handle (the
// fitted nodes of the first / last end_handle_s: their mean rotation and the shift that goes with it), blended in over
// the handle, so the pose across each end of the range is the start's own; each carried piece is reported.

#include "revisit_patches.h"
#include "revisit_terms.h"
#include "run_reporting.h"

#include <Eigen/Dense>

#include <array>
#include <string>
#include <utility>
#include <vector>

// corrected_nodes: the nodes the correction reaches (inside the ranges and between two knots), in order
std::vector<std::size_t> revisit_corrected_nodes(const RevisitTrack &start, const RevisitKnots &knots, const std::vector<std::pair<double, double>> &ranges);

// one carried piece (revisit_pieces.csv's row)
struct RevisitPiece
{
    std::string side; // "before", "after"
    double t_end = 0.0, handle_t0 = 0.0, handle_t1 = 0.0;
    int handle_nodes = 0, nodes = 0;
    double t_far = 0.0;
    Eigen::Vector3d shift = Eigen::Vector3d::Zero();
    Eigen::Vector3d turn_deg = Eigen::Vector3d::Zero();
    double spread_deg = 0.0, far_m = 0.0, lever_m = 0.0, blend_rate_deg_s = 0.0;
    std::array<double, 6> across{}; // the pose across the end against the start's: translation [m], rotation [deg]
    bool warn_move = false, warn_turn = false;
};

// carry_with_handle: `fitted` (the start corrected inside the range) with the walk before and after the fitted nodes
// `idx` (one range, contiguous) moved rigidly with the handle of handle_s
RevisitTrack revisit_carry_with_handle(const RevisitTrack &start, const RevisitTrack &fitted, const std::vector<std::size_t> &idx, double handle_s,
                                       const RevisitRule &rule, std::vector<RevisitPiece> &pieces, Logger &logger);

// carry_outside: the nodes the correction does not reach carried rigidly with the nearest node it reaches
RevisitTrack revisit_carry_outside(const RevisitTrack &start, const RevisitTrack &fitted, const std::vector<std::size_t> &idx);

// written_pose: the whole walk as written (end_handle_s 0: carry_outside; > 0: the handle, one range only; more ranges:
// empty `why` is set and the start is returned)
RevisitTrack revisit_written_pose(const RevisitTrack &start, const RevisitTrack &fitted, const RevisitKnots &knots,
                                  const std::vector<std::pair<double, double>> &ranges, const RevisitRule &rule, std::vector<RevisitPiece> &pieces,
                                  Logger &logger, std::string &why);
