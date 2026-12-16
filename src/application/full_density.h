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
#include <vector>

// a chunk's time on the recording's clock: its first and last node
struct ChunkTimes
{
    double first_s = 0.0, last_s = 0.0;
};

// the chunks whose time overlaps [from_s, to_s], in their order: a section of the walk needs only these
std::vector<std::size_t> chunks_covering(const std::vector<ChunkTimes> &chunks, double from_s, double to_s);

// the points of a section: those with a time in [from_s, to_s], in time order; more than `limit` thinned evenly in
// time (every k-th point) to at most `limit`, so a section larger than the limit is still shown whole, less dense
std::vector<SavedPoint> section_points(const std::vector<SavedPoint> &points, double from_s, double to_s, std::size_t limit);

// The loaded sections and when each was last used. At the limit the least recently used go first, never the one just
// added.
class LoadedSections
{
public:
    explicit LoadedSections(std::size_t limit_points) : limit_(limit_points) {}
    // adds a section of this many points (or uses it again, if it is there) and returns the sections to drop, oldest use
    // first; they are no longer counted
    std::vector<std::uint64_t> add(std::uint64_t section, std::size_t points);
    void use(std::uint64_t section);
    std::size_t points() const { return points_; }
    bool holds(std::uint64_t section) const;
    // takes a section out (the user deleted its mark); false if it is not held
    bool remove(std::uint64_t section);

private:
    struct Entry
    {
        std::uint64_t section;
        std::size_t points;
        std::uint64_t used;
    };
    std::size_t limit_;
    std::size_t points_ = 0;
    std::uint64_t clock_ = 0;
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
