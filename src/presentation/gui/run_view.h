#pragma once

// Fills the scene's session of the current run (presentation layer), without ImGui, GLFW or OpenGL: its point cloud
// preview and its trajectory, copied from the run's data on the main thread.

#include "scene.h"

#include <odometry_pipeline.h>
#include <saved_result.h>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <unordered_set>
#include <vector>

class GuiViewModel;
struct LoopOdometryRule;

// Live point cloud preview. Each finished window's stored (decimated) points are placed with that window's optimized
// trajectory and thinned to a display voxel across all windows. During the odometry only windows reported done are read
// (nothing writes them until post-processing); after the run the preview is rebuilt from the final, post-processed
// trajectory.
class PreviewCloud
{
public:
    static constexpr double first_voxel_m = 0.10;
    // at most this many points; at the limit the grid grows by coarser_by and the points shown are thinned onto it, so
    // the whole walk keeps growing, coarser (the user, 2026-12-15: a forest passed 3 million early and the view stopped)
    static constexpr std::size_t max_points = 5000000;
    static constexpr double coarser_by = 1.5;
    static constexpr std::size_t windows_per_frame = 4;

    void clear(Session &session);
    std::size_t next_window() const { return next_window_; }
    // Adds windows next_window() .. limit-1, at most windows_per_frame of them. sensor: where the LiDAR is in the IMU's
    // frame, as the points are.
    void add_windows(Session &session, const OdometryPipeline &run, std::size_t limit, const Eigen::Vector3d &sensor, Logger &logger);

private:
    void add_window(Session &session, const OdometryPipeline &run, std::size_t window, const Eigen::Vector3d &sensor, Logger &logger);

    // the shown points onto a coarser grid
    void coarsen(Session &session, Logger &logger);

    std::unordered_set<std::uint64_t> voxels_;
    std::size_t next_window_ = 0;
    double voxel_m_ = first_voxel_m;
};

// The trajectory as drawn: the node positions of the windows the odometry has finished during a run (it may still
// change the others), and of all windows once the run has ended.
class TrajectoryCopy
{
public:
    void clear(Session &session);
    // copies windows next_window .. limit-1
    void add_windows(Session &session, const OdometryPipeline &run, std::size_t limit);

private:
    std::size_t next_window_ = 0;
};

// What a run found about its windows: their verdicts (numbered from 1, as the odometry judged them) and, by the loop
// closure's rule for weak windows, whether the LiDAR held their travel.
std::vector<SessionWindow> found_windows(const std::vector<Window> &windows, const std::vector<WindowVerdict> &verdicts, const LoopOdometryRule &rule);

// A saved result into the session (per-term-probes 10.2): its overview cloud, its final trajectory with each node's
// window, and the windows' verdicts and LiDAR hold from its record (by the loop closure's rule of the result's own
// settings). Times from the trajectory's first node. A saved point's distance from the sensor is not kept (0).
void show_saved_result(Session &session, const SavedResult &result);

class RunView
{
public:
    RunView() { scene_.sessions.emplace_back(); }

    // a fresh run on this recording: the preview and the trajectory start empty
    void clear(const std::string &recording);
    // Adds what is ready: finished windows during the odometry, all windows after the run. True if there is more to add
    // than one frame takes.
    bool update(GuiViewModel &view_model);

    const Scene &scene() const { return scene_; }
    void pick(const std::optional<NodePick> &node) { scene_.pick = node; }

private:
    Session &session() { return scene_.sessions.front(); }

    Scene scene_;
    PreviewCloud cloud_;
    TrajectoryCopy trajectory_;
    bool was_running_ = false; // a run was going in the previous frame: its end triggers the final rebuild
    bool final_pending_ = false;
    double shown_start_s_ = 0.0;     // its first node's time: the cloud's times count from it
    std::uint64_t shown_result_ = 0; // the number of the saved result the session shows (GuiViewModel::shown_result)
    std::uint64_t run_result_open_ = 0; // the open of the finished run's own result, until it is shown or fails
};
