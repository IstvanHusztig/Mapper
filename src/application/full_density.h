#pragma once
// The result view's full density for marked sections (per-term-probes 10.2b, design D28; the user, 2026-12-15: only
// for the sections marked for analysis, drawn whole in every frame, nothing dropped while the camera moves), without a
// file or the graphics card: which chunks a section needs, its points within the limit, and which loaded sections go
// first at the limit.

#include "saved_result.h"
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
