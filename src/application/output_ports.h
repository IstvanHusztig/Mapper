#pragma once

// Output-side ports of a processing run (application layer):
//   ResultSink       - the result of one run (clouds, trajectories, poses, session, parameters, report)
//   ConfigRepository - loading and saving the settings
//   PassageReport    - the tables of the passage stage (stretches, portions, results, knots, updates, pieces)

#include "odometry_config.h"
#include "odometry_state.h"
#include "reflectivity.h"
#include "window.h"

#include <Eigen/Dense>

#include <cstddef>
#include <string>
#include <utility>
#include <vector>

// one trajectory node of an output chunk
struct TrajectoryRow
{
    std::pair<double, double> timestamps; // (timestamp, unix timestamp) [s]
    Eigen::Affine3d pose;                 // relative to the chunk's first node
    Eigen::Vector3d om_fi_ka;             // IMU orientation [rad]
};

struct SessionSummary
{
    double trajectory_length_m = 0.0;
    double elapsed_seconds = 0.0;
    double decimation = 0.0;
    int threshold_nr_poses = 0;
    bool index_poses = false; // index poses were written
    std::size_t chunk_count = 0;
};

// Receives a finished run in this order: begin, point_sizes, [reflectivity_response], [open_merged_cloud], per chunk chunk_cloud,
// [merged_cloud], chunk_trajectory, then [close_merged_cloud], chunk_poses, [index_poses], session, parameters,
// processing_results.
class ResultSink
{
public:
    virtual ~ResultSink() = default;
    virtual bool begin() = 0;
    // number of points of each window
    virtual void point_sizes(const std::vector<int> &sizes) = 0;
    // the response the clouds' reflectivity is normalized with, or was to be (use_cosine); a sink need not keep it
    virtual void reflectivity_response(const ReflectivityResponse &) {}
    // reflectivity_fields: the merged cloud carries the reflectivity's extra fields (every merged_cloud call gives them)
    virtual bool open_merged_cloud(bool reflectivity_fields) = 0;
    // a chunk's points relative to its first pose; fields: the reflectivity's extra fields, or none (null)
    virtual void chunk_cloud(std::size_t chunk, const std::vector<Eigen::Vector3d> &points,
                             const std::vector<unsigned short> &intensity, const std::vector<double> &timestamps,
                             const ReflectivityFields *fields) = 0;
    virtual void merged_cloud(const std::vector<Eigen::Vector3d> &world_points,
                              const std::vector<unsigned short> &intensity, const std::vector<double> &timestamps,
                              const ReflectivityFields *fields) = 0;
    // false: the result can't be written, stop saving
    virtual bool chunk_trajectory(std::size_t chunk, const std::vector<TrajectoryRow> &rows) = 0;
    virtual void close_merged_cloud() = 0;
    // the first pose of each chunk
    virtual void chunk_poses(const std::vector<Eigen::Affine3d> &first_poses) = 0;
    virtual void index_poses(const std::vector<std::vector<int>> &index_poses) = 0;
    virtual void session(const SessionSummary &summary) = 0;
    virtual void parameters(const OdometryConfig &config, const RunPaths &paths, const GuiPreferences &gui) = 0;
    virtual void processing_results(const OdometryConfig &config, const OdometryState &state,
                                    const std::vector<Window> &windows, double elapsed_seconds) = 0;
    // the first thing that could not be written, in words; empty: everything so far is
    virtual std::string not_written() const { return {}; }
};

// One table of the passage stage: `name` without an extension (passage_stretches, passage_portions, passage_result,
// passage_fit_p<n>, passage_updates_p<n>, passage_pieces_p<n>), the column names, and the rows as the stage formats
// them. The columns are the Python chain's files' columns, so the same tools read both; the stage owns them.
struct PassageReportTable
{
    std::string name;
    std::vector<std::string> columns;
    std::vector<std::vector<std::string>> rows;
};

class PassageReport
{
public:
    virtual ~PassageReport() = default;
    // false: the table could not be kept
    virtual bool table(const PassageReportTable &table) = 0;
};

class ConfigRepository
{
public:
    virtual ~ConfigRepository() = default;
    // overwrites only what the location contains; false if it can't be read
    virtual bool load(const std::string &location, OdometryConfig &config, RunPaths &paths, GuiPreferences &gui) = 0;
    virtual bool save(const std::string &location, const OdometryConfig &config, const RunPaths &paths, const GuiPreferences &gui) = 0;
};
