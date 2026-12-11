#pragma once

// What the view draws of a run (presentation layer): its point cloud preview and its trajectory, copied from the run's
// data on the main thread.

#include "renderer.h"

#include <odometry_pipeline.h>

#include <cstddef>
#include <cstdint>
#include <limits>
#include <unordered_set>
#include <vector>

class GuiViewModel;

// Live point cloud preview. Each finished window's stored (decimated) points are placed with that window's optimized
// trajectory and thinned to a display voxel across all windows. During the odometry only windows reported done are read
// (nothing writes them until post-processing); after the run the preview is rebuilt from the final, post-processed
// trajectory.
class PreviewCloud
{
public:
    static constexpr double voxel_m = 0.10;
    static constexpr std::size_t max_points = 3000000;
    static constexpr std::size_t windows_per_frame = 4;

    void clear();
    std::size_t next_window() const { return next_window_; }
    // adds windows next_window() .. limit-1, at most windows_per_frame of them
    void add_windows(const OdometryPipeline &run, std::size_t limit, Logger &logger);
    const std::vector<Vertex> &vertices() const { return vertices_; }
    // grows with every change of the points
    std::size_t revision() const { return revision_; }

private:
    bool add_window(const OdometryPipeline &run, std::size_t window, Logger &logger);
    void recolor();

    std::vector<Vertex> vertices_;
    std::unordered_set<std::uint64_t> voxels_;
    std::size_t next_window_ = 0;
    float z_min_ = std::numeric_limits<float>::max();
    float z_max_ = std::numeric_limits<float>::lowest();
    bool capped_ = false;
    std::size_t revision_ = 0;
};

// The trajectory as drawn: the node positions of the windows the odometry has finished during a run (it may still
// change the others), and of all windows once the run has ended.
class TrajectoryCopy
{
public:
    void clear();
    // copies windows next_window .. limit-1
    void add_windows(const OdometryPipeline &run, std::size_t limit);
    const std::vector<Eigen::Vector3f> &nodes() const { return nodes_; }

private:
    std::vector<Eigen::Vector3f> nodes_;
    std::size_t next_window_ = 0;
};

class RunView
{
public:
    // a fresh run: the preview and the trajectory start empty
    void clear();
    // Adds what is ready: finished windows during the odometry, all windows after the run. True if there is more to add
    // than one frame takes.
    bool update(GuiViewModel &view_model);

    const PreviewCloud &cloud() const { return cloud_; }
    const TrajectoryCopy &trajectory() const { return trajectory_; }

private:
    PreviewCloud cloud_;
    TrajectoryCopy trajectory_;
    bool was_running_ = false; // a run was going in the previous frame: its end triggers the final rebuild
    bool final_pending_ = false;
};
