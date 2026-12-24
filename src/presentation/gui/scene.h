#pragma once

// What the view draws (presentation layer), apart from any run and without ImGui, GLFW or OpenGL: a list of sessions,
// each a recording's point cloud and trajectory. Today there is one, the current run's (RunView fills it).

#include "colour.h"

#include <cloud_cubes.h>
#include <full_density.h>
#include <lidar_hold.h>
#include <place_notes.h>
#include <service_ports.h>
#include <window_verdict.h>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

struct CloudPoint
{
    Eigen::Vector3f position;
    float reflectivity; // as recorded
    float time_s;       // since the recording's start
    float distance_m = 0.0f; // from the sensor when it was measured
    std::uint8_t coarser = 255; // the overview's: on how many coarser grids it is kept (coarser_levels); 255: on all
    std::uint16_t normalized = 0; // the normalized reflectivity, where the session has it (in what was padding)
};

// points that go to the graphics card as one, cut into cubes (design D37)
struct CubedPoints
{
    std::vector<CloudPoint> points;
    std::vector<CloudCube> cubes; // of the points in the order they stand; empty: not cut (yet), drawn whole
    Eigen::AlignedBox3f box;      // of all cubes
    bool is_cut() const { return !cubes.empty(); }
    void set_cubes(std::vector<CloudCube> of_points);
    void cut(); // lays the points in their cubes' order, their levels from CloudPoint::coarser
};

// where every n-th of these points is
std::vector<Eigen::Vector3f> positions_of(const std::vector<CloudPoint> &points, std::size_t n = 1);

// a part of the session's cloud
struct CloudChunk : CubedPoints
{
    std::uint64_t revision = 0; // another one after every change, never the same twice in a session
};

// a section of the walk at full density, marked for analysis (per-term-probes 10.2b): its points and its time range
// (as CloudPoint::time_s), in place of the overview's own points in that range; its cubes' levels from section_finest_m
struct SectionCloud : CubedPoints
{
    std::uint64_t id = 0;
    float from_s = 0.0f, to_s = 0.0f;
    std::optional<SectionBall> ball; // a spot's pass: only the overview's points in it give way
    bool shown = true; // hidden by the user (10.4d): not drawn, the cloud's own points back where it lies
    std::vector<std::array<double, 2>> no_cloud; // parts of its time without a saved chunk cloud, on the recording's clock
    bool covers(const CloudPoint &p) const { return p.time_s >= from_s && p.time_s <= to_s && (!ball || ball->holds(p.position)); }
};

struct TrajectoryNode
{
    Eigen::Vector3f position;
    std::size_t window;  // from 0
    float time_s = 0.0f; // since the recording's start
};

// a place to check of a saved result (per-term-probes 10.3: the report's places, result_places.h), in the session's
// coordinates; the user's note too (10.3b): its words edited, or a place the user added at a node
struct ScenePlace
{
    std::string id;    // P<first>-<last>, the report's; A<n>, one the user added
    std::string title; // its name in the list: the found words, or what the user wrote
    std::string words; // the user's note below the title
    std::size_t first_window = 0, last_window = 0; // indices into Session::windows, inclusive
    int first_number = 0, last_number = 0;         // the record's window numbers (1-based), as saved
    bool added = false;                            // added by the user at a node
    std::optional<double> time_s;                  // an added place: its node's time, on the recording's clock; a section: its first
    std::optional<double> end_time_s;              // a section the user marked (10.4): its last node's time
    std::string symptom;                           // what the user saw there (place_symptoms); empty: not said
    std::size_t first_node = 0, last_node = 0;     // a located section: its nodes, indices into the session's trajectory
    std::optional<Eigen::Vector3f> spot;           // a spot of the cloud the user marked (10.4, D35): where, in the session's coordinates
    std::vector<std::array<double, 2>> passes;     // a spot: the walk's passes near it, on the recording's clock
    float spot_radius_m = 0.5f;                    // a spot: the passes that measured it are looked for this far around it (10.5, D39)
    std::vector<PassColour> pass_colours;          // a spot: the colours the user picked for its passes (10.5b)
    bool merging = false;                          // a spot marked to merge this result with another one (merge-two-clouds)
    std::vector<std::uint64_t> full_density;       // the full density's number of each of its ranges (section_ranges); 0: none loaded
    // the user's choice for its full density (10.4d), the window's only (not saved): hidden, its points stay in memory
    // and are not drawn; unloaded, they are not asked for at all until loaded again
    bool hidden = false, unloaded = false;
    bool located = false;                          // it has nodes: centre and radius hold
    Eigen::Vector3f centre = Eigen::Vector3f::Zero(); // the middle one of its nodes (an added place: its node)
    float radius_m = 0.0f;                            // the largest distance of a node from the centre
};

// what the run found about one of its windows
struct SessionWindow
{
    std::optional<WindowVerdict> verdict; // empty: not judged
    LidarHold lidar = LidarHold::NotMeasured;
};

// what its part of the trajectory is coloured by
enum class WindowState
{
    NotJudged,
    Good,    // no flag
    Warning, // a flag, or the LiDAR did not hold the travel
    Bad      // bent severely
};
WindowState window_state(const SessionWindow &window);

class Session
{
public:
    static constexpr std::size_t chunk_points = 100000;

    std::string name;
    Colour colour; // among other sessions
    bool shown = true;
    Eigen::Affine3f placement = Eigen::Affine3f::Identity(); // of everything in it, in the scene
    std::optional<Colour> one_colour;                        // its cloud and trajectory drawn in it (the preview of a merge)
    std::vector<SessionWindow> windows;                      // by TrajectoryNode::window; empty until a run has ended
    std::vector<ScenePlace> places;                          // a saved result's places to check (empty during a run)
    std::uint64_t result_number = 0;    // the shown result's open number (OpenResult::shown_result); 0: none
    std::string places_file_problem;    // the result's places_to_check.json cannot be used: why (it is never written over)
    std::string places_note;                                 // why there are none (no record, not judged)
    std::vector<ScenePlace> found_places;                    // what the result's record gives, for "the found places again"
    double start_s = 0.0;                                    // the recording's clock at the first node (TrajectoryNode::time_s is from it)
    std::vector<int> window_numbers;                         // the record's number of each window (a saved result)

    void add_point(const CloudPoint &point);
    void clear_cloud();
    // keeps one point per voxel of this grid, the first in the cloud's order (the live preview at its limit, the user
    // 2026-12-15: a coarser grid instead of stopping)
    void thin_cloud(float grid_m);
    const std::vector<CloudChunk> &cloud() const { return chunks_; }
    // every chunk that changed cut into cubes, its points laid in their order (design D37); the revision stays, so call
    // it before the points go to the graphics card
    void cut_cloud(ParallelExecutor &parallel);
    // the grid the points' coarser levels start from; a cloud thinned evenly onto one grid (the live preview) has that
    // grid as its coarsest
    double cloud_finest_m = 0.025;
    bool normalized_reflectivity = false; // its points have CloudPoint::normalized; a cleared cloud has none
    void set_even_grid(double grid_m) { cloud_finest_m = grid_m / coarser_grid_m(1.0, coarser_grid_levels); }
    // A section at full density: the cloud's own points in its time range are taken out of the cloud (kept aside) and
    // come back when the last section covering them goes. Both cleared with the cloud. A section of an id already there
    // replaces it.
    void add_section(SectionCloud section);
    void drop_section(std::uint64_t id);
    // shown or hidden (10.4d); hidden, the cloud's points in it come back, unless a shown section covers them
    void set_section_shown(std::uint64_t id, bool shown);
    const std::vector<SectionCloud> &sections() const { return sections_; }
    // the shown sections' points
    std::size_t section_points() const;
    // the cloud's points drawn now: all of it but those inside a section
    std::size_t shown_cloud_points() const;
    std::size_t points() const { return points_; }
    // Another number whenever the cloud's own points are others (a point more, cleared, thinned); the same while they
    // only move between the cloud and what a section hides.
    std::uint64_t cloud_content() const { return content_; }
    // every n-th of the cloud's own points, those a section hides too: where they are
    std::vector<Eigen::Vector3f> cloud_positions(std::size_t n = 1) const;
    // all of them, those a section hides too
    std::vector<CloudPoint> cloud_points() const;
    // the ends of a mode's ramp: the time from the lowest to the highest, all others without the lowest and the
    // highest 2 % of the points (a few stray ones would take most of the colours); a place is the one in the scene
    ValueRange range(ColourMode mode) const;

    // one that was not judged where there is none
    SessionWindow window(std::size_t number) const { return number < windows.size() ? windows[number] : SessionWindow(); }

    void add_node(const TrajectoryNode &node);
    void clear_nodes();
    const std::vector<TrajectoryNode> &nodes() const { return nodes_; }
    std::uint64_t nodes_revision() const { return nodes_revision_; }

private:
    std::vector<CloudChunk> chunks_;
    std::vector<SectionCloud> sections_;
    std::vector<CloudPoint> hidden_; // the cloud's points inside a section, out of chunks_
    void hide_inside(const SectionCloud &section);
    void restore_outside_sections();
    void append_to_chunks(const CloudPoint &point);
    std::uint64_t revision_ = 0;
    std::uint64_t content_ = 0;
    std::size_t points_ = 0;
    ValueRange times_;
    std::vector<std::uint32_t> reflectivities_; // points by reflectivity
    std::vector<std::uint32_t> normalized_;     // and by the normalized one
    std::vector<std::uint32_t> places_[3];      // points by x, y and z (place_step_m in scene.cpp)
    std::vector<std::uint32_t> distances_;      // points by distance, per 0.1 m
    std::vector<TrajectoryNode> nodes_;
    std::uint64_t nodes_revision_ = 0;
};

// a part of the walk, both times on the recording's clock, as the GUI shows it: "0:12 to 1:30" from the walk's start
std::string from_to(const Session &session, double from_s, double to_s);

struct NodePick
{
    std::size_t session, node;
};

struct Scene
{
    std::vector<Session> sessions;
    std::optional<NodePick> pick; // the node the user clicked on

    // the picked node's session; nullptr: none is picked, or it is gone or hidden
    const Session *picked_session() const;
    // of it; only if there is one
    const TrajectoryNode &picked_node() const { return sessions[pick->session].nodes()[pick->node]; }

    // of the shown sessions
    std::size_t points() const;
    ValueRange range(ColourMode mode) const;
    // what is drawn for the mode chosen: a cloud without normalized values (a running recording, a run that saved none)
    // shows the reflectivity as recorded
    ColourMode shown_mode(ColourMode chosen) const;
    // where they are in the scene
    std::vector<Eigen::Vector3f> shown_points() const;
    std::vector<Eigen::Vector3f> shown_nodes() const;
};
