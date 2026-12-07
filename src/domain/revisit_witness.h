#pragma once

// The witness (change passage-fit-stage, design D1, D6, task 5.7): a port of tools/revisit_fit.py's class_displacement
// and between_ranges (check --between) and of tools/passage_chain.py's witness_ranges and judge_witness. The walk
// before a portion's range and after it is read on the start and on the result, only from pairs with one view on each
// side; per direction the later side's displacement against the earlier with its sigma over voxels; a judged direction
// that grew by more than 3 cm and three sigmas contradicts the portion.

#include "revisit_pairs.h"
#include "revisit_patches.h"

#include <Eigen/Dense>

#include <array>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

// PortionRule's witness constants
struct RevisitWitnessRule
{
    double witness_s = 20.0;
    double witness_worse_m = 0.03;
    double witness_sigmas = 3.0;
    double witness_min_s = 1.0;
};

// class_displacement: per axis (rows of `axes`) the displacement from the pairs whose normal faces it, robust, its sigma
// over the clusters (G/(G-1) small-sample factor); NaN where not held (min_info) or too few clusters (min_voxels)
std::pair<Eigen::Vector3d, Eigen::Vector3d> revisit_class_displacement(const std::vector<Eigen::Vector3d> &normals, const std::vector<double> &d,
                                                                       const Eigen::Matrix3d &axes,
                                                                       const std::vector<std::array<std::int64_t, 3>> &cluster, const RevisitRule &rule,
                                                                       int passes = 4);

// between_ranges: the later range's displacement against the earlier, from the pairs with one view in each; in AXES order
// (vertical, along, sideways)
struct RevisitBetween
{
    long long n = 0;
    Eigen::Vector3d comp = Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());
    Eigen::Vector3d sigma = Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());
    std::array<long long, 3> count{}, voxels{};
};
RevisitBetween revisit_between_ranges(const RevisitPatches &P, const RevisitTravel &travel, const std::vector<std::pair<double, double>> &ranges,
                                      const RevisitRule &rule, const RevisitParallelFor &parallel);

// witness_ranges: up to witness_s before and after portion k's range, cut at the walk and the neighbouring portions
struct RevisitWitnessRanges
{
    std::optional<std::pair<double, double>> before, after;
    std::vector<std::string> notes;
};
RevisitWitnessRanges revisit_witness_ranges(const std::vector<std::pair<int, std::pair<double, double>>> &portions, std::size_t k,
                                            std::pair<double, double> walk, const RevisitWitnessRule &rule);

// judge_witness: per direction (along, sideways, vertical) the readings (pairs, displacement, sigma) before and after
struct RevisitWitnessReading
{
    long long n = 0;
    double comp = 0.0, sigma = 0.0;
};
struct RevisitWitnessDirection
{
    std::string axis;
    long long n_start = 0, n_result = 0;
    double before = 0.0, after = 0.0, sigma_start = 0.0, sigma_result = 0.0;
    bool judged = false, worse = false;
    std::string why;
};
struct RevisitWitness
{
    std::string outcome; // contradicted, supported, not judged along
    std::vector<std::string> worse;
    std::vector<RevisitWitnessDirection> directions;
};
inline constexpr std::array<const char *, 3> REVISIT_WITNESS_AXES{"along", "sideways", "vertical"};
// readings in REVISIT_WITNESS_AXES order
RevisitWitness revisit_judge_witness(const std::array<RevisitWitnessReading, 3> &start, const std::array<RevisitWitnessReading, 3> &result,
                                     long long min_pairs, const RevisitWitnessRule &rule);
// a between reading as the chain reads it: in REVISIT_WITNESS_AXES order, the displacement and the sigma rounded as
// revisit_check.csv prints them (4 decimals; NaN stays NaN)
std::array<RevisitWitnessReading, 3> revisit_witness_reading(const RevisitBetween &b);
