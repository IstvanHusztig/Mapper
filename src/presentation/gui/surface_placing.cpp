#include "surface_placing.h"

#include "overview_thinning.h"

#include <algorithm>
#include <cmath>

namespace
{
    constexpr std::size_t most_surfaces = 8; // Tab goes no deeper
}

SurfaceRule surface_rule_for(const std::array<double, 3> &grids_m, std::size_t overview_level)
{
    SurfaceRule rule;
    const double finest = *std::min_element(grids_m.begin(), grids_m.end()), flat = grids_m[0];
    if (finest <= 0.0 || flat <= 0.0)
        return rule;
    rule.spacing_m = overview_level == 0 ? flat : std::max(flat, coarser_grid_m(finest, static_cast<int>(overview_level)));
    return rule;
}

SurfaceRule surface_rule_for(const std::array<double, 3> &grids_m, const CubeView &view)
{
    SurfaceRule rule = surface_rule_for(grids_m, std::size_t{0});
    if (view.perspective())
        rule.spacing_per_m = view.spacing_per_m();
    else
        rule.spacing_m = std::max(rule.spacing_m, view.spacing_per_m());
    return rule;
}

std::optional<SpotAt> spot_at(const SurfaceHit &hit, const Scene &scene, const Session &shown)
{
    if (hit.session >= scene.sessions.size() || &scene.sessions[hit.session] != &shown)
        return std::nullopt;
    return SpotAt{shown.placement.inverse() * hit.position, shown.start_s + static_cast<double>(hit.time_s)};
}

void SurfacePlacing::start(PlacingFor purpose)
{
    purpose_ = purpose;
    shown_.reset();
    layer_ = 0;
    step_ = 0;
}

void SurfacePlacing::cancel()
{
    purpose_.reset();
    shown_.reset();
    cursor_.reset();
    built_.reset();
    picker_.clear(); // its memory: hundreds of megabytes with a section at full density
}

SurfacePlacing::Stamp SurfacePlacing::stamp_of(const PlacingFrame &frame)
{
    Stamp s{frame.map_to_clip, frame.width, frame.height, frame.drawn.overview_level, frame.drawn.spacing_px, frame.drawn.shown, {}};
    for (const Session &session : frame.scene->sessions)
    {
        s.clouds.push_back(session.shown ? 1 : 0);
        for (const CloudChunk &chunk : session.cloud())
        {
            s.clouds.push_back(chunk.revision);
            s.clouds.push_back(chunk.is_cut() ? 1 : 0); // cutting it lays its points anew
        }
        for (const SectionCloud &section : session.sections())
        {
            s.clouds.push_back(section.id);
            s.clouds.push_back(section.points.size());
            s.clouds.push_back(section.shown ? 1 : 0);
        }
    }
    return s;
}

bool SurfacePlacing::update(const PlacingFrame &frame, ParallelExecutor &parallel)
{
    if (!active() || !frame.scene)
        return false;
    cursor_ = frame.cursor;

    Stamp now = stamp_of(frame);
    if (!built_ || !(*built_ == now))
    {
        shown_.reset();
        built_.reset();
        if (!frame.still)
            return true;
        picker_.build(*frame.scene, frame.drawn, frame.map_to_clip, frame.width, frame.height, parallel);
        built_ = std::move(now);
    }
    look_up(frame);
    return false;
}

// the surfaces under the cursor; the layer chosen by Tab followed by its depth while the mouse moves
void SurfacePlacing::look_up(const PlacingFrame &frame)
{
    const int step = step_;
    step_ = 0;
    if (!frame.cursor)
    {
        shown_.reset();
        return;
    }
    const std::size_t wanted = layer_ == 0 && step <= 0 ? 1 : most_surfaces;
    const std::vector<SurfaceHit> hits = picker_.surfaces_at(*frame.cursor, frame.rule, wanted);
    if (hits.empty())
    {
        shown_.reset();
        return;
    }
    std::size_t k = 0;
    if (layer_ > 0 && hits.size() > 1)
    {
        // the surface nearest in depth to the one followed, never the first: that one is reached by Shift+Tab
        k = 1;
        for (std::size_t i = 2; i < hits.size(); i++)
            if (std::abs(hits[i].distance_m - layer_depth_) < std::abs(hits[k].distance_m - layer_depth_))
                k = i;
    }
    if (step > 0)
        k = std::min(k + static_cast<std::size_t>(step), hits.size() - 1);
    else if (step < 0)
        k -= std::min(k, static_cast<std::size_t>(-step));
    layer_ = k;
    layer_depth_ = hits[k].distance_m;
    behind_first_m_ = hits[k].distance_m - hits[0].distance_m;
    shown_ = hits[k];
}

std::optional<Placed> SurfacePlacing::place()
{
    if (!active() || !shown_)
        return std::nullopt;
    const Placed placed{*purpose_, *shown_};
    cancel();
    return placed;
}
