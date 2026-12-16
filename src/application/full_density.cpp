#include "full_density.h"

#include <algorithm>

std::vector<std::size_t> chunks_covering(const std::vector<ChunkTimes> &chunks, double from_s, double to_s)
{
    std::vector<std::size_t> out;
    for (std::size_t c = 0; c < chunks.size(); c++)
        if (chunks[c].last_s >= from_s && chunks[c].first_s <= to_s)
            out.push_back(c);
    return out;
}

std::vector<SavedPoint> section_points(const std::vector<SavedPoint> &points, double from_s, double to_s, std::size_t limit)
{
    std::vector<SavedPoint> inside;
    for (const SavedPoint &p : points)
        if (p.time_s >= from_s && p.time_s <= to_s)
            inside.push_back(p);
    std::stable_sort(inside.begin(), inside.end(), [](const SavedPoint &a, const SavedPoint &b) { return a.time_s < b.time_s; });
    if (inside.size() <= limit)
        return inside;
    if (limit == 0)
        return {};
    // every k-th point, k the smallest step that keeps it within the limit
    const std::size_t step = (inside.size() + limit - 1) / limit;
    std::vector<SavedPoint> thinned;
    thinned.reserve(inside.size() / step + 1);
    for (std::size_t i = 0; i < inside.size(); i += step)
        thinned.push_back(inside[i]);
    return thinned;
}

std::vector<std::uint64_t> LoadedSections::add(std::uint64_t section, std::size_t points)
{
    const std::uint64_t now = ++clock_;
    auto it = std::find_if(entries_.begin(), entries_.end(), [&](const Entry &e) { return e.section == section; });
    if (it != entries_.end())
    {
        it->used = now;
        return {};
    }
    entries_.push_back({section, points, now});
    points_ += points;
    std::vector<std::uint64_t> dropped;
    while (points_ > limit_ && entries_.size() > 1)
    {
        // the just added one has the latest use, so it is never the oldest while another is there
        auto oldest = std::min_element(entries_.begin(), entries_.end(), [](const Entry &a, const Entry &b) { return a.used < b.used; });
        dropped.push_back(oldest->section);
        points_ -= oldest->points;
        entries_.erase(oldest);
    }
    return dropped;
}

void LoadedSections::use(std::uint64_t section)
{
    for (Entry &e : entries_)
        if (e.section == section)
            e.used = ++clock_;
}

bool LoadedSections::holds(std::uint64_t section) const
{
    return std::any_of(entries_.begin(), entries_.end(), [&](const Entry &e) { return e.section == section; });
}

double points_within_frame(float size_px)
{
    // measured at these sizes (million points)
    constexpr float size[] = {1.4f, 4.0f, 6.0f};
    constexpr double million[] = {6.6, 5.9, 5.9};
    if (size_px <= size[0])
        return million[0] * 1e6;
    if (size_px >= size[2])
        return million[2] * 1e6;
    const int k = size_px <= size[1] ? 0 : 1;
    return 1e6 * (million[k] + (million[k + 1] - million[k]) * (size_px - size[k]) / (size[k + 1] - size[k]));
}

int overview_level(const std::array<std::size_t, coarser_grid_levels + 1> &shown_at, std::size_t section_points, float size_px)
{
    if (section_points == 0)
        return 0;
    const double within = points_within_frame(size_px);
    for (int l = 0; l <= coarser_grid_levels; l++)
        if (static_cast<double>(shown_at[static_cast<std::size_t>(l)] + section_points) <= within)
            return l;
    return coarser_grid_levels;
}

bool LoadedSections::remove(std::uint64_t section)
{
    const auto at = std::find_if(entries_.begin(), entries_.end(), [&](const Entry &e) { return e.section == section; });
    if (at == entries_.end())
        return false;
    points_ -= at->points;
    entries_.erase(at);
    return true;
}
