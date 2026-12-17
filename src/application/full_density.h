#pragma once
// The result view's full density for marked sections (per-term-probes 10.2b, design D28; the user, 2026-12-15: only
// for the sections marked for analysis, drawn whole in every frame, nothing dropped while the camera moves), without a
// file or the graphics card: which chunks a section needs, its points within the limit, and which loaded sections go
// first at the limit.

#include "overview_thinning.h"
#include "saved_result.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

// a chunk's time on the recording's clock: its first and last node
struct ChunkTimes
{
    double first_s = 0.0, last_s = 0.0;
};

// the chunks whose time overlaps [from_s, to_s], in their order: a section of the walk needs only these
std::vector<std::size_t> chunks_covering(const std::vector<ChunkTimes> &chunks, double from_s, double to_s);

// a ball around a spot, in the result's coordinates (the user, 2026-12-17): a spot's passes keep only the points in
// it, what is compared between the passes; a pass's time alone holds everything the sensor saw then, tens of metres
// around
struct SectionBall
{
    Eigen::Vector3f centre = Eigen::Vector3f::Zero();
    float radius_m = 0.0f;
    bool holds(const Eigen::Vector3f &p) const { return (p - centre).squaredNorm() <= radius_m * radius_m; }
};

// the points of a section: those with a time in [from_s, to_s] (and in the ball, if one is given), in time order;
// more than `limit` thinned evenly in time (every k-th point) to at most `limit`, so a section larger than the limit is
// still shown whole, less dense
std::vector<SavedPoint> section_points(const std::vector<SavedPoint> &points, double from_s, double to_s, std::size_t limit,
                                       const std::optional<SectionBall> &ball = std::nullopt);

// Whether a section just read joins the loaded ones (the user, 2026-12-17: never a silent swap). Within the limit (the
// marked points, an app setting) it does; over it only once the user agreed, told that the rest of the cloud is then
// drawn thinner until sections are removed, and only within `room`, the points a frame leaves the sections with the
// overview at its coarsest; beyond that never.
enum class SectionFit
{
    Fits,
    NeedsConsent,
    NoRoom
};
SectionFit section_fit(std::size_t loaded, std::size_t added, std::size_t limit, std::size_t room, bool consent);

// how the marked sections' full density stands, for the places list
struct FullDensityState
{
    std::size_t loaded_points = 0;
    std::size_t limit = 0;          // the marked points (app setting)
    std::size_t waiting = 0;        // read, but over the limit: they wait for the user's consent
    std::size_t waiting_points = 0;
    std::size_t no_room = 0;        // over the room a frame leaves even with the overview at its coarsest
    bool over_limit = false;        // the user agreed to go over the limit for this result
};

// The loaded sections and their points. Nothing goes on its own: a section goes when its mark is deleted or changed.
class LoadedSections
{
public:
    void add(std::uint64_t section, std::size_t points);
    std::size_t points() const { return points_; }
    bool holds(std::uint64_t section) const;
    // takes a section out (the user deleted its mark); false if it is not held
    bool remove(std::uint64_t section);

private:
    struct Entry
    {
        std::uint64_t section;
        std::size_t points;
    };
    std::size_t points_ = 0;
    std::vector<Entry> entries_;
};

// What the overview is drawn on while marked sections are loaded (the user, 2026-12-15: option 2, its estimate from the
// camera close to the section): the overview thinned harder (coarser_levels), so that it and the sections stay within
// the points that draw within a frame's 33 ms.

// the points drawn within 33 ms in 95 % of frames at this point size, the worse of two cameras (the whole map in view,
// close to a marked section), measured on Livox 4 with a section of 4.5 M points at 1920 x 1080 (design D28): 6.6 M at
// 1.4 px, 5.9 M at 4 and at 6 px; linear between them, the nearest beyond
double points_within_frame(float size_px);

// The coarser level to draw the overview at: 0 without sections (the overview whole, as without marks) or when all
// fits; otherwise the first level at which the overview's points and the sections' stay within points_within_frame;
// the coarsest when none does. shown_at[l]: the overview's points drawn at level l (shown_at[0] all of them).
int overview_level(const std::array<std::size_t, coarser_grid_levels + 1> &shown_at, std::size_t section_points, float size_px);
// the points the marked sections may have in all with the overview at its coarsest level, within a frame (0 if not even
// that fits); over the limit the sections may grow up to it (section_fit)
std::size_t section_room(const std::array<std::size_t, coarser_grid_levels + 1> &shown_at, float size_px);
