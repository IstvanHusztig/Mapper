#pragma once

// Fills the scene's session of the current run (presentation layer), without ImGui, GLFW or OpenGL: its point cloud
// preview and its trajectory, copied from the run's data on the main thread.

#include "scene.h"

#include <odometry_pipeline.h>
#include <place_notes.h>
#include <saved_result.h>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <unordered_set>
#include <string>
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
// settings). Times from the trajectory's first node. A saved point's distance from the sensor is not kept (0). The
// places to check: the list the user left in the result (places_to_check.json, per-term-probes 10.3b), else the found
// places; the found ones are kept beside it (Session::found_places).
void show_saved_result(Session &session, const SavedResult &result);

// ---- the places to check as notes (per-term-probes 10.3b) ----
// the radius an added place is drawn and approached with, around its node
inline constexpr float added_place_radius_m = 5.0f;
// notes as the session's places, located on its nodes (a range of windows: their nodes' mean; an added place: the node
// nearest its time); a note whose windows the session does not have is left out
std::vector<ScenePlace> scene_places(const Session &session, const PlaceNotes &notes);
// the session's places as notes, to be saved
PlaceNotes place_notes_of(const Session &session);
// how many found places the list no longer has, and those appended again at its end (how many)
int missing_found_places(const Session &session);
int restore_found_places(Session &session);
// a place the user adds at a node of the session's trajectory, at the end of the list (id A<n>); false: no such node
bool add_place_at(Session &session, std::size_t node, const std::string &title);
// a section the user marks (per-term-probes 10.4): the nodes from one to the other (either order) and their windows, at
// the end of the list (id A<n>); false: no such node, or the same one twice
bool add_section(Session &session, std::size_t from_node, std::size_t to_node, const std::string &title);
// a spot of the cloud the user marks (per-term-probes 10.4, design D35): at position (the session's coordinates), its
// time on the recording's clock (the point's), the window that measured it and the walk's passes within near_m of it, at
// the end of the list (id A<n>); false: the session has no nodes
bool add_spot_at(Session &session, const Eigen::Vector3f &position, double time_s, const std::string &title, double near_m);
// a spot's passes (D35, passes_near with 2 s): the walk's nodes within near_m; the window that measured it is one of them
// even when its node was farther
std::vector<std::array<double, 2>> spot_passes(const Session &session, const Eigen::Vector3f &position, double time_s, double near_m);
// what of a place is loaded at full density: a section its time range, a spot each of its passes, others nothing
std::vector<std::array<double, 2>> section_ranges(const ScenePlace &place);
// the node whose time is the last at or before a time on the recording's clock (the first node before it); empty: no nodes.
// For a point's time: a point belongs to the node before it (points are stamped after their node), unlike nearest_node
std::optional<std::size_t> node_at_time(const Session &session, double time_s);
// the nodes between two times on the recording's clock: their mean and the largest distance from it; false: none
bool locate_range(const Session &session, double from_s, double to_s, Eigen::Vector3f &centre, float &radius_m);
// the node nearest a time on the recording's clock; empty: no nodes. For a node's own time (a picked node, a section's
// ends), where both rules give that node; a point's time takes node_at_time
std::optional<std::size_t> nearest_node(const Session &session, double time_s);
// a place on the nodes a..b (indices, inclusive): their mean, the largest distance from it, their windows
void locate_section(const Session &session, std::size_t a, std::size_t b, ScenePlace &place);
// the marked section whose nodes hold this node (the one marked last, drawn on top); empty: none
std::optional<std::size_t> section_at_node(const Session &session, std::size_t node);

// The scene's sessions as the tabs show them (design D38): the run's (its live preview and trajectory, the Processing
// tab) and the opened result's (the Results tab). The view draws the one of the tab in front.
class RunView
{
public:
    static constexpr std::size_t run_index = 0, result_index = 1;

    RunView();

    // a fresh run on this recording: the preview and the trajectory start empty
    void clear(const std::string &recording);
    // Adds what is ready: finished windows during the odometry, all windows after the run, the opened result and its
    // sections (during a run nothing new is read for the result: open_result and load_section refuse then). True if
    // there is more to add than one frame takes.
    bool update(GuiViewModel &view_model);

    // what changed of the clouds cut into cubes (Session::cut_cloud): once a frame, before they are drawn
    void cut_clouds(ParallelExecutor &parallel)
    {
        for (Session &s : scene_.sessions)
            s.cut_cloud(parallel);
    }

    const Scene &scene() const { return scene_; }
    void pick(const std::optional<NodePick> &node) { scene_.pick = node; }
    // the view shows this session (run_index or result_index: the tab in front) and only it
    void show(std::size_t session);
    // the session the view shows
    const Session &front_session() const { return scene_.sessions[shown_]; }
    // the opened result's session, for the places the user changes (per-term-probes 10.3b)
    Session &result_session() { return scene_.sessions[result_index]; }
    // the folder of the finished run's own result, once it is shown (each only once; empty otherwise): for its tab
    std::string take_run_result_shown();
    // the result's tab closed: its session emptied (the result itself is closed by OpenResult::close)
    void clear_result();

private:
    Session &run_session() { return scene_.sessions[run_index]; }
    // the parts of update
    void run_ended(GuiViewModel &view_model);
    void take_saved_result(GuiViewModel &view_model);
    void take_sections(GuiViewModel &view_model);
    bool add_finished_windows(GuiViewModel &view_model);
    bool add_final_preview(GuiViewModel &view_model);

    Scene scene_;
    std::size_t shown_ = run_index;
    PreviewCloud cloud_;
    TrajectoryCopy trajectory_;
    bool was_running_ = false; // a run was going in the previous frame: its end triggers the final rebuild
    bool final_pending_ = false;
    double shown_start_s_ = 0.0;     // the result's first node's time: its cloud's times count from it
    std::uint64_t shown_result_ = 0; // the number of the saved result the result's session shows (OpenResult::shown_result)
    std::uint64_t run_result_open_ = 0; // the open of the finished run's own result, until it is shown or fails
    std::string run_result_shown_;      // its folder once shown, until taken
};
