#pragma once

// Placing a spot or the rotation point with the crosshair (presentation layer; per-term-probes 10.4b, design D36),
// without ImGui, GLFW or OpenGL: the mode, the surface under the cursor, Tab to the next surface and back, and what a
// click places. The window draws the crosshair from shown() and hands the frame, the keys and the click in.

#include "place_marks.h"
#include "surface_pick.h"

#include <Eigen/Core>

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

enum class PlacingFor
{
    Spot,          // a spot of the places to check
    RotationPoint, // the camera's
};

// what the window hands in each frame while placing
struct PlacingFrame
{
    const Scene *scene = nullptr;
    DrawnCloud drawn;
    Eigen::Matrix4f map_to_clip = Eigen::Matrix4f::Identity();
    float width = 0.0f, height = 0.0f; // the view's
    std::optional<Eigen::Vector2f> cursor; // in the view; none when the mouse is elsewhere or over a panel
    bool still = true;                     // no button held and the camera not moving
    SurfaceRule rule;
};

struct Placed
{
    PlacingFor purpose = PlacingFor::Spot;
    SurfaceHit hit;
};

// the rule with the spacing of flat surfaces as drawn: the overview's flat grid (grids_m by CellKind, as
// SavedResult::cloud_grids_m), at a coarser level its grid if that is coarser; the default spacing without grids
SurfaceRule surface_rule_for(const std::array<double, 3> &grids_m, std::size_t overview_level);
// the same for an overview thinned by its distance (DrawnCloud::spacing_px): the spacing grows with it
SurfaceRule surface_rule_for(const std::array<double, 3> &grids_m, const CubeView &view);

// the spot a placed hit marks on the shown session: its coordinates and the recording's clock; none for a hit on another
// session
std::optional<SpotAt> spot_at(const SurfaceHit &hit, const Scene &scene, const Session &shown);

class SurfacePlacing
{
public:
    void start(PlacingFor purpose);
    void cancel();
    bool active() const { return purpose_.has_value(); }
    std::optional<PlacingFor> purpose() const { return purpose_; }

    // once per frame while active. The points are sorted again once the view stands still after a change (the camera,
    // the view's size, the points drawn); meanwhile nothing is shown. Returns true while that sorting is owed: the
    // window draws another frame.
    bool update(const PlacingFrame &frame, ParallelExecutor &parallel);
    // Tab and Shift+Tab: the next surface behind, the one before; taken at the next update
    void next_surface() { step_ += 1; }
    void previous_surface() { step_ -= 1; }

    // the surface the crosshair lies on; none without one under the cursor
    const std::optional<SurfaceHit> &shown() const { return shown_; }
    // its number along the line of sight (0: the first), and how far it is behind the first [m]
    std::size_t layer() const { return layer_; }
    float behind_first_m() const { return behind_first_m_; }
    // the points are being sorted: the view moved and has not stood still since
    bool waiting() const { return active() && !built_; }

    // the cursor of the last update, in the view; none outside it or over a panel
    const std::optional<Eigen::Vector2f> &cursor() const { return cursor_; }

    // a click: what is placed, and the mode ends; none (and the mode goes on) without a surface under the cursor
    std::optional<Placed> place();

private:
    // what the sorted points depend on
    struct Stamp
    {
        Eigen::Matrix4f map_to_clip = Eigen::Matrix4f::Zero();
        float width = 0.0f, height = 0.0f;
        std::size_t level = 0;
        float spacing_px = 0.0f;
        bool shown = false;
        std::vector<std::uint64_t> clouds; // per session: shown, then each chunk's revision and each section's id and size
        bool operator==(const Stamp &) const = default;
    };
    static Stamp stamp_of(const PlacingFrame &frame);
    void look_up(const PlacingFrame &frame);

    std::optional<PlacingFor> purpose_;
    SurfacePicker picker_;
    std::optional<Stamp> built_;
    std::optional<SurfaceHit> shown_;
    std::size_t layer_ = 0;
    float layer_depth_ = 0.0f; // the chosen surface's distance, followed while the mouse moves
    float behind_first_m_ = 0.0f;
    int step_ = 0;
    std::optional<Eigen::Vector2f> cursor_;
};
