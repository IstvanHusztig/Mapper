#pragma once

// What a portion's fit reads, made from the windows, the stations and the IMU as tools/passage_chain.py hands it to
// tools/revisit_fit.py (application): the walk's nodes, the points of a range, the stations along, the IMU at the nodes,
// and the witness's reading. Used by the stage (passage_stage) and by its checks against the Python (passage_checks), so
// that a check reads exactly what the stage reads. Beside them the few helpers both write their tables and log with.

#include "imu_sample.h"
#include "output_ports.h"
#include "passage_stations.h"
#include "revisit_fit.h"
#include "revisit_witness.h"
#include "run_reporting.h"
#include "window.h"

#include <chrono>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace passage_inputs
{
std::string num(double x);                                             // every digit a double needs to be read back
std::string seconds_text(std::chrono::steady_clock::time_point since); // the seconds since then, one decimal
void keep(PassageReport *report, const PassageReportTable &table, Logger &logger); // to the report, if there is one

PassageTrack track_of(const std::vector<Window> &windows);
std::vector<double> node_unix_seconds(const std::vector<Window> &windows); // every node's unix stamp

struct FitPoints // a range's points: their node (global), their place in the node's frame, their time
{
    std::vector<std::int32_t> node;
    std::vector<Eigen::Vector3d> xyz;
    std::vector<double> t;
};
// false: the points of a window could not be read
bool fit_points(const PassageTrack &track, const PassageWindowPoints &load, const std::vector<std::pair<double, double>> &ranges, FitPoints &out);

RevisitTrack start_of(const PassageTrack &track, const std::vector<Eigen::Vector3d> &positions);
RevisitAlong along_of(const PassageTrack &track, const PassageStationsResult &st, const std::vector<int> &numbers, const RevisitRule &rule);
RevisitImu revisit_imu_of(const Imu &imu, double node_t0, double node_unix0);
// `why`: the reason it cannot be made, else left empty
RevisitInertial inertial_of(const RevisitTrack &start, const std::vector<double> &node_unix_s, const RevisitImu &rimu, const Imu &imu,
                            const std::vector<std::pair<double, double>> &ranges, const RevisitRule &rule, Logger &logger, std::string &why);
RevisitBetween witness_of(const RevisitTrack &pose, const FitPoints &fp, const std::vector<std::pair<double, double>> &ranges,
                          const RevisitParallelFor &parallel);
} // namespace passage_inputs
