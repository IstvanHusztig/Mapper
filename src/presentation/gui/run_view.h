#pragma once

// Fills the scene's session of the current run (presentation layer), without ImGui, GLFW or OpenGL: its point cloud
// preview and its trajectory, copied from the run's data on the main thread.

#include "scene.h"

#include <odometry_pipeline.h>
#include <place_notes.h>
#include <saved_result.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <unordered_set>
#include <string>
#include <vector>

// the two clouds of a merge's preview, told apart on the dark and the light background
inline constexpr std::array<Colour, 2> merge_colours{Colour{0.24f, 0.62f, 0.95f}, Colour{0.98f, 0.58f, 0.16f}};

class GuiViewModel;
class OpenResult;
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
// nearest its time); a note whose windows the session does not have is left out, and added to left_out
std::vector<ScenePlace> scene_places(const Session &session, const PlaceNotes &notes, PlaceNotes *left_out = nullptr);
// the session's places as notes, to be saved; after them the ones it could not show (places_not_here), so that a save
// never loses what the user wrote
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
// the same without passes: a merging spot, only its name and position
bool add_merging_spot_at(Session &session, const Eigen::Vector3f &position, double time_s, const std::string &title);
// a spot's passes (D35, passes_near with 2 s): the walk's nodes within near_m; the window that measured it is one of them
// even when its node was farther
std::vector<std::array<double, 2>> spot_passes(const Session &session, const Eigen::Vector3f &position, double time_s, double near_m);
// what of a place is loaded at full density: a section its time range, a spot to look into each of its passes, others nothing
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

// The scene's sessions as the tabs show them (design D38): one per Processing tab (its run's live preview and
// trajectory) and one per Results tab (its opened result). The view draws the one of the tab in front. A session keeps
// its place in the scene while its tab is open; a closed tab's place is emptied and used again.
class RunView
{
public:
    // the sessions of tab 0, which is no tab of the window: always there, for a view without tabs (the tests)
    static constexpr std::size_t run_index = 0, result_index = 1;

    RunView();

    // the view shows this tab's session and only it; its session is made when the tab is new. With a Processing tab
    // shown result_session() is tab 0's, which is empty.
    void show_run(std::uint64_t tab);
    void show_result(std::uint64_t tab);
    // the preview of a merge: both results' clouds, each in one colour, the second one moved
    void show_merge(const std::array<std::uint64_t, 2> &tabs, const Eigen::Affine3f &second_in_first);
    bool has_result(std::uint64_t tab) const { return results_.contains(tab); }
    // a tab closed: its points and nodes go
    void close(std::uint64_t tab);
    // a fresh run on this recording in this tab: its preview and its trajectory start empty. A preview still being
    // rebuilt from the run before, in any tab, ends as it is: that run's data is gone.
    void run_started(std::uint64_t tab, const std::string &recording);
    // The run of this tab (GuiViewModel::run) has ended: its final trajectory at once. rebuild_preview: its cloud too,
    // from the final trajectory (update, a few windows per frame); otherwise the odometry's stays until its result is
    // shown (drop_preview).
    void run_ended(GuiViewModel &view_model, bool rebuild_preview);
    void rebuild_preview(std::uint64_t tab);
    // its result is shown in a tab of its own: the run's tab gives up its cloud
    void drop_preview(std::uint64_t tab);
    // a preview is being rebuilt from the last run's data: no other run may start yet
    bool rebuilding() const;
    // Adds what is ready: finished windows during the odometry, the rebuilt preview after the run, the opened results
    // and their sections (during a run nothing new is read for them: open_result and load_section refuse then). True if
    // there is more to add than one frame takes. run_loading: the run is reading its recording, its data is not touched.
    bool update(GuiViewModel &view_model, bool run_loading = false);

    // what changed of the clouds cut into cubes (Session::cut_cloud): once a frame, before they are drawn
    void cut_clouds(ParallelExecutor &parallel)
    {
        for (Session &s : scene_.sessions)
            s.cut_cloud(parallel);
    }

    const Scene &scene() const { return scene_; }
    void pick(const std::optional<NodePick> &node) { scene_.pick = node; }
    // the session the view shows
    const Session &front_session() const { return scene_.sessions[shown_]; }
    // the shown Results tab's session, for the places the user changes (per-term-probes 10.3b)
    Session &result_session() { return result_session(result_tab_); }
    Session &result_session(std::uint64_t tab) { return scene_.sessions[results_.at(tab).session]; }
    // the scene's index of the session shown before this one (the tab in front before)
    std::size_t shown_before() const { return shown_before_; }

private:
    struct RunPreview
    {
        std::size_t session = 0; // its place in the scene
        PreviewCloud cloud;
        TrajectoryCopy trajectory;
        bool rebuild = false; // from the final trajectory, not finished yet
    };
    struct ShownResult
    {
        std::size_t session = 0;
        double start_s = 0.0;     // its first node's time: its cloud's times count from it
        std::uint64_t number = 0; // the result its session shows (OpenResult::shown_result); 0: none
    };
    Session &session_of_run(const RunPreview &run) { return scene_.sessions[run.session]; }
    // a place in the scene for a new tab: a closed one's, or a new one
    std::size_t take_session();
    void show(std::size_t session);
    // the parts of update
    void take_saved_result(OpenResult &opened, ShownResult &shown);
    void take_sections(OpenResult &opened, ShownResult &shown);
    bool add_finished_windows(GuiViewModel &view_model, RunPreview &run);
    bool add_final_preview(GuiViewModel &view_model, RunPreview &run);

    Scene scene_;
    std::size_t shown_ = run_index, shown_before_ = run_index;
    std::uint64_t result_tab_ = 0;
    std::map<std::uint64_t, RunPreview> runs_;     // by tab
    std::map<std::uint64_t, ShownResult> results_; // by tab
    std::vector<std::size_t> free_sessions_;       // closed tabs' places
};
