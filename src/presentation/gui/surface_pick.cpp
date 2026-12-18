#include "surface_pick.h"

#include <Eigen/Eigenvalues>
#include <Eigen/LU>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <optional>

struct SurfacePicker::Near
{
    Eigen::Vector3f position;
    float along = 0.0f;      // the line of sight, from its origin
    float away2 = 0.0f;      // from the line, squared
    std::uint32_t point = 0; // among all sources'
};

// the points around a place of the line of sight
struct SurfacePicker::Patch
{
    double radius = 0.0;
    Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
    Eigen::Vector3d normal = Eigen::Vector3d::Zero();
    bool flat = false;
    double nearest = 0.0; // the nearest point's distance from the place
    const Near *nearest_point = nullptr;
};

void SurfacePicker::clear()
{
    sources_.clear();
    placements_.clear();
    tile_start_.clear();
    tile_nearest_.clear();
    entries_.reset();
    count_ = room_ = 0;
    columns_ = rows_ = 0;
}

namespace
{
    constexpr std::uint32_t not_in_view = std::numeric_limits<std::uint32_t>::max();
}

// pieces of the sources, each on a thread: the points' tiles and depths, then each into its place
struct SurfacePicker::Piece
{
    std::size_t source, begin, end;
    std::vector<std::uint32_t> tile;
    std::vector<float> depth;
    std::vector<std::uint32_t> count; // per tile; then where its next point of the tile goes
};

void SurfacePicker::take_sources(const Scene &scene, const DrawnCloud &drawn, const Eigen::Matrix4f &map_to_clip)
{
    sources_.clear();
    placements_.clear();
    for (const Session &session : scene.sessions)
        placements_.push_back(session.placement);
    std::uint32_t total = 0;
    for_each_drawn_run(scene, drawn, map_to_clip, height_, [&](std::size_t s, const std::vector<CloudPoint> &points, std::size_t level, std::vector<PointRun> runs) {
        sources_.push_back({&points, s, total, level, std::move(runs)});
        total += static_cast<std::uint32_t>(points.size());
    });
}

void SurfacePicker::project(Piece &piece, const Eigen::Matrix4f &map_to_clip, std::size_t tiles) const
{
    // the depth along the camera's axis: clip w in perspective; in orthographic projection clip z over its scale
    const float depth_scale = perspective_ ? 1.0f : 1.0f / map_to_clip.row(2).head<3>().norm();
    const Source &source = sources_[piece.source];
    const Eigen::Matrix4f m = map_to_clip * placements_[source.session].matrix();
    piece.tile.assign(piece.end - piece.begin, not_in_view);
    piece.depth.resize(piece.end - piece.begin);
    piece.count.assign(tiles, 0);
    for (const PointRun &run : source.runs)
        project_run(piece, source, m, depth_scale, std::max<std::size_t>(piece.begin, run.first), std::min<std::size_t>(piece.end, run.first + run.count));
}

void SurfacePicker::project_run(Piece &piece, const Source &source, const Eigen::Matrix4f &to_clip, float depth_scale, std::size_t from, std::size_t to) const
{
    for (std::size_t i = from; i < to; i++)
    {
        const CloudPoint &point = (*source.points)[i];
        if (point.coarser < source.level)
            continue;
        const Eigen::Vector4f clip = to_clip * Eigen::Vector4f(point.position.x(), point.position.y(), point.position.z(), 1.0f);
        const auto pixel = clip_to_pixel(clip, width_, height_);
        if (!pixel)
            continue;
        const float x = pixel->x(), y = pixel->y();
        if (!(x >= 0.0f && x < width_ && y >= 0.0f && y < height_))
            continue;
        const std::uint32_t tile = static_cast<std::uint32_t>(static_cast<int>(y) / tile_px * columns_ + static_cast<int>(x) / tile_px);
        piece.tile[i - piece.begin] = tile;
        piece.depth[i - piece.begin] = perspective_ ? clip.w() : (clip.z() + 1.0f) * depth_scale;
        piece.count[tile]++;
    }
}

void SurfacePicker::place(std::vector<Piece> &pieces, std::size_t tiles, ParallelExecutor &parallel)
{
    std::uint32_t next = 0;
    for (std::size_t t = 0; t < tiles; t++)
    {
        tile_start_[t] = next;
        for (Piece &piece : pieces)
        {
            const std::uint32_t here = piece.count[t];
            piece.count[t] = next;
            next += here;
        }
    }
    tile_start_[tiles] = next;
    count_ = next;
    if (count_ > room_)
    {
        entries_.reset();
        room_ = count_ + count_ / 8;
        entries_ = std::make_unique_for_overwrite<Entry[]>(room_);
    }
    parallel.for_each_index(pieces.size(), [&](std::size_t n) {
        Piece &piece = pieces[n];
        const Source &source = sources_[piece.source];
        const Eigen::Affine3f &placement = placements_[source.session];
        const std::uint32_t first = source.first + static_cast<std::uint32_t>(piece.begin);
        for (std::size_t i = 0; i < piece.tile.size(); i++)
            if (piece.tile[i] != not_in_view)
                entries_[piece.count[piece.tile[i]]++] = {placement * (*source.points)[piece.begin + i].position, piece.depth[i], first + static_cast<std::uint32_t>(i)};
    });
}

// nearest first in each tile: a lookup reads a tile only as deep as it can reach the line of sight
void SurfacePicker::sort_tiles(std::size_t tiles, ParallelExecutor &parallel)
{
    constexpr std::size_t sort_entries = 50000; // per task, at least: the points can crowd into a few tiles
    std::vector<std::size_t> from{0};
    for (std::size_t t = 1; t < tiles; t++)
        if (tile_start_[t] - tile_start_[from.back()] >= sort_entries)
            from.push_back(t);
    from.push_back(tiles);
    tile_nearest_.assign(tiles, std::numeric_limits<float>::infinity());
    parallel.for_each_index(from.size() - 1, [&](std::size_t n) {
        for (std::size_t t = from[n]; t < from[n + 1]; t++)
        {
            std::sort(entries_.get() + tile_start_[t], entries_.get() + tile_start_[t + 1], [](const Entry &a, const Entry &b) { return a.depth < b.depth; });
            if (tile_start_[t] < tile_start_[t + 1])
                tile_nearest_[t] = entries_[tile_start_[t]].depth;
        }
    });
    deepest_ = 0.0f;
    for (std::size_t t = 0; t < tiles; t++)
        if (tile_start_[t] < tile_start_[t + 1])
            deepest_ = std::max(deepest_, entries_[tile_start_[t + 1] - 1].depth);
}

void SurfacePicker::build(const Scene &scene, const DrawnCloud &drawn, const Eigen::Matrix4f &map_to_clip, float width, float height,
                          ParallelExecutor &parallel)
{
    width_ = width;
    height_ = height;
    columns_ = static_cast<int>(std::ceil(width / tile_px));
    rows_ = static_cast<int>(std::ceil(height / tile_px));
    perspective_ = map_to_clip.row(3).head<3>().norm() > 1e-6f;
    pixels_ = map_to_clip.row(1).head<3>().cast<double>().norm() * height / 2.0;
    clip_to_map_ = map_to_clip.cast<double>().inverse();
    const std::size_t tiles = static_cast<std::size_t>(columns_) * static_cast<std::size_t>(rows_);
    tile_start_.assign(tiles + 1, 0);
    take_sources(scene, drawn, map_to_clip);

    constexpr std::size_t piece_points = 500000;
    std::vector<Piece> pieces;
    for (std::size_t k = 0; k < sources_.size(); k++)
        for (std::size_t begin = 0; begin < sources_[k].points->size(); begin += piece_points)
            pieces.push_back({k, begin, std::min(begin + piece_points, sources_[k].points->size()), {}, {}, {}});
    parallel.for_each_index(pieces.size(), [&](std::size_t n) { project(pieces[n], map_to_clip, tiles); });
    place(pieces, tiles, parallel);
    sort_tiles(tiles, parallel);
}

const SurfacePicker::Source &SurfacePicker::source_of(std::uint32_t point) const
{
    return *std::prev(std::upper_bound(sources_.begin(), sources_.end(), point, [](std::uint32_t p, const Source &s) { return p < s.first; }));
}

SurfacePicker::Ray SurfacePicker::ray_through(const Eigen::Vector2f &cursor) const
{
    const double x = 2.0 * cursor.x() / width_ - 1.0, y = 1.0 - 2.0 * cursor.y() / height_;
    const auto at = [&](double z) {
        const Eigen::Vector4d p = clip_to_map_ * Eigen::Vector4d(x, y, z, 1.0);
        return Eigen::Vector3d(p.head<3>() / p.w());
    };
    const Eigen::Vector3d start = at(-1.0);
    return {start, (at(1.0) - start).normalized()};
}

namespace
{
    // how far a tile of this size is from the cursor on the screen, squared; 0 within `free_px` of it
    double tile_away2(const Eigen::Vector2f &cursor, int column, int row, double size, double free_px)
    {
        const auto gap = [size](double px, int tile) { return std::max({0.0, tile * size - px, px - (tile + 1) * size}); };
        const double dx = gap(cursor.x(), column), dy = gap(cursor.y(), row), away2 = dx * dx + dy * dy;
        return away2 <= free_px * free_px ? 0.0 : away2;
    }
}

// the points within the largest patch's radius of the line of sight, by their place along it
std::vector<SurfacePicker::Near> SurfacePicker::near_line(const Eigen::Vector2f &cursor, const Ray &ray, const SurfaceRule &rule, double farthest) const
{
    std::vector<Near> near_points;
    const double reach = rule.max_radius_at(0.0);
    // off the view's middle a metre across the line of sight takes more pixels: at most by this factor
    double stretch = 1.0;
    if (perspective_)
        stretch += (cursor - Eigen::Vector2f(width_ / 2.0f, height_ / 2.0f)).cast<double>().squaredNorm() / (pixels_ * pixels_);
    const double metre_px = pixels_ * stretch; // at depth 1
    const double limit_px = perspective_ ? rule.max_pixels : std::min(rule.max_pixels, metre_px * reach);
    // this near to the cursor on the screen a point is within reach at any depth: the spacing grows with it
    const double any_depth_px = perspective_ ? metre_px * rule.max_spacings * rule.spacing_per_m : 0.0;
    const auto tile_of = [](double px, int count) { return std::clamp(static_cast<int>(std::floor(px / tile_px)), 0, count - 1); };
    const int column0 = tile_of(cursor.x() - limit_px, columns_), column1 = tile_of(cursor.x() + limit_px, columns_);
    const int row0 = tile_of(cursor.y() - limit_px, rows_), row1 = tile_of(cursor.y() + limit_px, rows_);
    for (int row = row0; row <= row1; row++)
        for (int column = column0; column <= column1; column++)
        {
            const std::size_t tile = static_cast<std::size_t>(row) * static_cast<std::size_t>(columns_) + static_cast<std::size_t>(column);
            const double away2_px = tile_away2(cursor, column, row, tile_px, any_depth_px), nearest = tile_nearest_[tile];
            // a point of the tile is within reach of the line only where its depth times its distance on the screen is small
            if (nearest > farthest || away2_px > limit_px * limit_px || (perspective_ && away2_px * nearest * nearest > metre_px * metre_px * reach * reach))
                continue;
            const double deepest = perspective_ && away2_px > 0.0 ? std::min(farthest, metre_px * reach / std::sqrt(away2_px)) : farthest;
            for (std::uint32_t e = tile_start_[tile]; e < tile_start_[tile + 1]; e++)
            {
                if (entries_[e].depth > deepest)
                    break;
                const Eigen::Vector3d position = entries_[e].position.cast<double>();
                const double along = (position - ray.origin).dot(ray.direction);
                if (const double away2 = (position - ray.origin - along * ray.direction).squaredNorm(), within = rule.max_radius_at(along); away2 <= within * within)
                    near_points.push_back({entries_[e].position, static_cast<float>(along), static_cast<float>(away2), entries_[e].point});
            }
        }
    std::sort(near_points.begin(), near_points.end(), [](const Near &a, const Near &b) { return a.along < b.along; });
    return near_points;
}

namespace
{
    // the points' middle and their thinnest direction; flat when they are thin against their middle spread
    struct Spread
    {
        Eigen::Vector3d centroid, normal;
        bool flat = false;
    };

    Spread spread_of(const std::vector<Eigen::Vector3d> &points, double flat)
    {
        Spread s;
        s.centroid.setZero();
        for (const Eigen::Vector3d &p : points)
            s.centroid += p;
        s.centroid /= static_cast<double>(points.size());
        Eigen::Matrix3d c = Eigen::Matrix3d::Zero();
        for (const Eigen::Vector3d &p : points)
            c += (p - s.centroid) * (p - s.centroid).transpose();
        const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(c);
        const Eigen::Vector3d spread = solver.eigenvalues().cwiseMax(0.0).cwiseSqrt();
        s.normal = solver.eigenvectors().col(0);
        s.flat = spread[1] > 0.1 * spread[2] && spread[0] <= flat * spread[1];
        return s;
    }

    // do the points stand around the place, seen along this direction, with no wider gap between two of them
    bool surrounded(const std::vector<Eigen::Vector3d> &points, const Eigen::Vector3d &place, const Eigen::Vector3d &along, double widest_gap_deg)
    {
        const Eigen::Vector3d u = along.unitOrthogonal(), v = along.cross(u);
        std::vector<double> angles;
        for (const Eigen::Vector3d &p : points)
            angles.push_back(std::atan2((p - place).dot(v), (p - place).dot(u)));
        if (angles.size() < 3)
            return false;
        std::sort(angles.begin(), angles.end());
        double widest = angles.front() + 2.0 * std::numbers::pi - angles.back();
        for (std::size_t i = 1; i < angles.size(); i++)
            widest = std::max(widest, angles[i] - angles[i - 1]);
        return widest * 180.0 / std::numbers::pi <= widest_gap_deg;
    }
}

std::vector<SurfaceHit> SurfacePicker::surfaces_at(const Eigen::Vector2f &cursor, const SurfaceRule &rule, std::size_t max_surfaces) const
{
    if (count_ == 0 || max_surfaces == 0)
        return {};
    // from near to far, four times as deep each time, until the surfaces asked for are found: a place tried lies within
    // the reach of the last one, moves by at most the reach and reads the points within the reach of where it comes to
    const auto beyond = [&](double distance_m) { return 3.0 * rule.max_radius_at(distance_m) + 0.1; };
    for (double farthest = 4.0; farthest < deepest_; farthest *= 4.0)
        if (std::vector<SurfaceHit> hits = surfaces_within(cursor, rule, max_surfaces, farthest);
            hits.size() == max_surfaces && hits.back().distance_m + beyond(hits.back().distance_m) <= farthest)
            return hits;
    return surfaces_within(cursor, rule, max_surfaces, std::numeric_limits<double>::max());
}

// one line of sight: the points near it, the patches around places on it, and the surfaces found
class SurfacePicker::Search
{
public:
    Search(const SurfacePicker &picker, const Eigen::Vector2f &cursor, const SurfaceRule &rule, double farthest)
        : picker_(picker), rule_(rule), ray_(picker.ray_through(cursor)), points_(picker.near_line(cursor, ray_, rule, farthest))
    {
        // the points nearer to the line; where they already fill a patch the rest need not be read
        for (const Near &p : points_)
            if (const double within = core_reach(p.along); p.away2 <= within * within)
                core_.push_back(p);
    }

    std::vector<SurfaceHit> surfaces(std::size_t max_surfaces)
    {
        std::vector<SurfaceHit> hits;
        double tried = -std::numeric_limits<double>::max();
        for (const Near &seed : core_) // a surface has a point this near to the line of sight
        {
            // a place every sixth of the reach is enough: each is moved onto the surface beside it
            const double reach = rule_.max_radius_at(seed.along);
            if (seed.along < tried + reach / 6.0)
                continue;
            tried = seed.along;
            // all surfaces nearer than this one are known: a place moves by at most the reach
            if (hits.size() >= max_surfaces && seed.along > hits[max_surfaces - 1].distance_m + reach)
                break;
            double along = seed.along;
            const std::optional<Patch> patch = settled_patch(along);
            if (!patch || along <= 0.0 || !on_surface(*patch, along) || known(hits, *patch, along))
                continue;
            const SurfaceHit hit = hit_of(*patch, along);
            hits.insert(std::upper_bound(hits.begin(), hits.end(), hit, [](const SurfaceHit &a, const SurfaceHit &b) { return a.distance_m < b.distance_m; }), hit);
        }
        if (hits.size() > max_surfaces)
            hits.resize(max_surfaces);
        return hits;
    }

private:
    // the radius that a patch usually keeps to, this far along the line
    double core_reach(double along) const
    {
        return std::min(rule_.max_radius_at(along), std::max(rule_.min_radius_m, rule_.around_spacings * rule_.spacing_at(along)));
    }

    // the points within the radius of the place this far along the line, with their squared distances
    void gather(const std::vector<Near> &from, double along, const Eigen::Vector3d &place, double radius)
    {
        around_.clear();
        auto it = std::lower_bound(from.begin(), from.end(), along - radius, [](const Near &p, double a) { return p.along < a; });
        for (; it != from.end() && it->along <= along + radius; ++it)
            if (const double d2 = (it->position.cast<double>() - place).squaredNorm(); d2 <= radius * radius)
                around_.emplace_back(d2, &*it);
    }

    // the patch around the place this far along the line; none with too few points
    std::optional<Patch> patch_at(double along)
    {
        const Eigen::Vector3d place = ray_.origin + along * ray_.direction;
        gather(core_, along, place, core_reach(along));
        if (around_.size() < rule_.neighbours)
            gather(points_, along, place, rule_.max_radius_at(along));
        if (around_.size() < rule_.neighbours)
            return std::nullopt;
        const auto by_distance = [](const auto &a, const auto &b) { return a.first < b.first; };
        std::nth_element(around_.begin(), around_.begin() + static_cast<std::ptrdiff_t>(rule_.neighbours - 1), around_.end(), by_distance);
        Patch patch;
        patch.radius = std::max(std::sqrt(around_[rule_.neighbours - 1].first), rule_.min_radius_m);
        const auto nearest = std::min_element(around_.begin(), around_.end(), by_distance);
        patch.nearest = std::sqrt(nearest->first);
        patch.nearest_point = nearest->second;
        around_.erase(std::remove_if(around_.begin(), around_.end(), [&](const auto &a) { return a.first > patch.radius * patch.radius; }), around_.end());
        positions_.clear();
        for (std::size_t i = 0; i < around_.size(); i += around_.size() / rule_.fitted + 1)
            positions_.push_back(around_[i].second->position.cast<double>());
        const Spread spread = spread_of(positions_, rule_.flat);
        patch.centroid = spread.centroid;
        patch.normal = spread.normal;
        patch.flat = spread.flat && std::abs(spread.normal.dot(ray_.direction)) > 0.03;
        return patch;
    }

    // the place moved onto the surface beside it, at most four times; none when it leaves the seed's reach
    std::optional<Patch> settled_patch(double &along)
    {
        const double seed = along;
        std::optional<Patch> patch = patch_at(along);
        for (int k = 0; patch && k < 4; k++)
        {
            const double to = patch->flat ? (patch->centroid - ray_.origin).dot(patch->normal) / ray_.direction.dot(patch->normal)
                                          : (patch->centroid - ray_.origin).dot(ray_.direction);
            const bool settled = std::abs(to - along) < 0.005;
            along = to;
            if (std::abs(along - seed) > rule_.max_radius_at(seed))
                return std::nullopt; // a place farther along the surface finds it
            if (settled)
                break;
            patch = patch_at(along);
        }
        return patch;
    }

    // some of the points within the radius of the place, evenly taken
    std::vector<Eigen::Vector3d> within(const Eigen::Vector3d &place, double radius) const
    {
        std::vector<Eigen::Vector3d> near_place;
        const double along = (place - ray_.origin).dot(ray_.direction);
        const auto first = std::lower_bound(points_.begin(), points_.end(), along - radius, [](const Near &p, double a) { return p.along < a; });
        const auto last = std::upper_bound(first, points_.end(), along + radius, [](double a, const Near &p) { return a < p.along; });
        const std::ptrdiff_t step = (last - first) / static_cast<std::ptrdiff_t>(10 * rule_.fitted) + 1;
        for (std::ptrdiff_t i = 0; i < last - first; i += step)
            if (const Eigen::Vector3d p = first[i].position.cast<double>(); (p - place).squaredNorm() <= radius * radius)
                near_place.push_back(p);
        return near_place;
    }

    // no hole at the place, and the patch centred on it or standing around it
    bool on_surface(const Patch &patch, double along) const
    {
        const Eigen::Vector3d place = ray_.origin + along * ray_.direction;
        if (patch.nearest > std::max(rule_.hole * patch.radius, rule_.spacing_at(along)))
            return false;
        const bool centred = patch.nearest <= rule_.hole * patch.radius && (patch.centroid - place).norm() <= rule_.edge * patch.radius;
        return centred || surrounded(within(place, std::max(patch.radius, rule_.around_spacings * rule_.spacing_at(along))), place,
                                     patch.flat ? patch.normal : ray_.direction, rule_.widest_gap_deg);
    }

    bool known(const std::vector<SurfaceHit> &hits, const Patch &patch, double along) const
    {
        const double facing = patch.flat ? std::abs(patch.normal.dot(ray_.direction)) : 1.0;
        return std::any_of(hits.begin(), hits.end(), [&](const SurfaceHit &h) { return std::abs(h.distance_m - along) * facing < patch.radius / 2.0; });
    }

    SurfaceHit hit_of(const Patch &patch, double along) const
    {
        SurfaceHit hit;
        hit.position = (ray_.origin + along * ray_.direction).cast<float>();
        hit.flat = patch.flat;
        hit.normal = (!patch.flat ? Eigen::Vector3d(-ray_.direction) : patch.normal.dot(ray_.direction) > 0.0 ? Eigen::Vector3d(-patch.normal) : patch.normal).cast<float>();
        hit.distance_m = static_cast<float>(along);
        hit.radius_m = static_cast<float>(patch.radius);
        const Source &source = picker_.source_of(patch.nearest_point->point);
        hit.session = source.session;
        hit.time_s = (*source.points)[patch.nearest_point->point - source.first].time_s;
        return hit;
    }

    const SurfacePicker &picker_;
    const SurfaceRule &rule_;
    const Ray ray_;
    const std::vector<Near> points_;
    std::vector<Near> core_;
    std::vector<std::pair<double, const Near *>> around_;
    std::vector<Eigen::Vector3d> positions_;
};

std::vector<SurfaceHit> SurfacePicker::surfaces_within(const Eigen::Vector2f &cursor, const SurfaceRule &rule, std::size_t max_surfaces, double farthest) const
{
    return Search(*this, cursor, rule, farthest).surfaces(max_surfaces);
}
