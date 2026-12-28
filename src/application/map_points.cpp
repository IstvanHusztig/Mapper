#include "map_points.h"

#include "holdout.h"
#include "ndt_map.h"

#include <algorithm>
#include <functional>
#include <utility>

namespace
{
    // the points from number `begin` on, one after the other; only the windows that hold one of them are read
    bool visit_from(const MapPoints &map, std::size_t begin, PointStore &point_store, const std::function<void(const Point3Di &)> &visit, std::string &why)
    {
        for (std::size_t k = begin; k < map.kept.size(); k++)
            visit(map.kept[k]);
        std::size_t first = map.kept.size(); // the number of the window's first point
        for (const MapWindow &w : map.windows)
        {
            const std::size_t end = first + w.points;
            if (end > begin)
            {
                std::vector<Point3Di> points;
                if (!read_window_points(point_store, w.window, map.holdout_block_s, points, why))
                    return false;
                if (points.size() != w.points)
                {
                    why = "window " + std::to_string(w.window + 1) + ": " + std::to_string(points.size()) + " points read again from " +
                          point_store.location() + ", " + std::to_string(w.points) + " went into the map";
                    return false;
                }
                points = placed_points(std::move(points), w.poses);
                for (std::size_t k = std::max(begin, first); k < end; k++)
                    visit(points[k - first]);
            }
            first = end;
        }
        return true;
    }
}

std::size_t MapPoints::size() const
{
    std::size_t n = kept.size();
    for (const MapWindow &w : windows)
        n += w.points;
    return n;
}

bool read_window_points(PointStore &point_store, std::size_t window, double holdout_block_s, std::vector<Point3Di> &points, std::string &why)
{
    if (!point_store.load(PointSet::WindowIntermediate, window, points))
    {
        why = "window " + std::to_string(window + 1) + ": its points cannot be read from " + point_store.location();
        return false;
    }
    remove_held_out(points, holdout_block_s);
    return true;
}

std::vector<Point3Di> placed_points(std::vector<Point3Di> points, const std::vector<Eigen::Affine3d> &poses)
{
    for (Point3Di &p : points)
        p.point = poses[p.index_pose] * p.point;
    return points;
}

bool all_map_points(const MapPoints &map, PointStore &point_store, std::vector<Point3Di> &out, std::string &why)
{
    out.clear();
    out.reserve(map.size());
    return visit_from(map, 0, point_store, [&](const Point3Di &p) { out.push_back(p); }, why);
}

bool newer_half_of_map_points(const MapPoints &map, PointStore &point_store, double cell_m, std::vector<Point3Di> &out, std::string &why)
{
    const std::size_t begin = map.size() / 2;
    out.clear();
    if (cell_m <= 0.0)
        return visit_from(map, begin, point_store, [&](const Point3Di &p) { out.push_back(p); }, why);

    // Which point of a cell stays depends on the order of all of them, so the cells of all are needed, but not the points:
    // the windows are read twice, first for the cells, then for the points that stay.
    const Eigen::Vector3d cell(cell_m, cell_m, cell_m);
    std::vector<PointBucketIndex> cells;
    cells.reserve(map.size() - begin);
    if (!visit_from(map, begin, point_store,
                    [&](const Point3Di &p) { cells.push_back({static_cast<int>(cells.size()), ndt_cell_index(p.point, cell)}); }, why))
        return false;
    const std::vector<int> stay = first_of_each_cell(std::move(cells));

    std::vector<std::pair<int, std::size_t>> places; // the number of a point that stays, its place in `out`
    places.reserve(stay.size());
    for (std::size_t k = 0; k < stay.size(); k++)
        places.emplace_back(stay[k], k);
    std::sort(places.begin(), places.end());
    out.resize(stay.size());
    int number = 0;
    auto next = places.cbegin();
    return visit_from(map, begin, point_store,
                      [&](const Point3Di &p)
                      {
                          if (next != places.cend() && next->first == number++)
                              out[(next++)->second] = p;
                      },
                      why);
}
