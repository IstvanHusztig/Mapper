#include "reference_map_step.h"

#include "holdout.h"
#include "map_points.h"
#include "ndt_map.h"

#include <utility>

namespace
{
    void add_to_maps(OdometryState &state, std::vector<Point3Di> &points, const Eigen::Vector3d &viewport, const OdometryConfig &params)
    {
        update_rgd(params.in_out_params_indoor, state.buckets_indoor, points, viewport, params.use_exact_ndt_bucket_statistics);
        if (params.ablation_study_use_hierarchical_rgd)
            update_rgd(params.in_out_params_outdoor, state.buckets_outdoor, points, viewport, params.use_exact_ndt_bucket_statistics);
    }
}

void seed_map(OdometryState &state, const OdometryConfig &params)
{
    auto pp = state.initial_points;
    remove_held_out(pp, params.holdout_block_s);
    for (int i = 0; i < pp.size(); i++)
        pp[i].point = state.m_g * pp[i].point;

    add_to_maps(state, pp, state.m_g.translation(), params);
}

MapUpdate add_window_to_map(const std::vector<Point3Di> &intermediate_points, const Window &window, std::size_t i, WindowLoopCarry &carry,
                            OdometryState &state, const OdometryConfig &params, PointStore &point_store)
{
    carry.map_points.holdout_block_s = params.holdout_block_s;
    carry.map_points.windows.push_back({i, intermediate_points.size(), window.poses});

    MapUpdate update;
    if (carry.acc_distance > params.sliding_window_trajectory_length_threshold)
    {
        std::vector<Point3Di> newer;
        if (!newer_half_of_map_points(carry.map_points, point_store, params.decimation, newer, update.error))
            return update;
        update.rebuilt = true;
        carry.map_rebuilds++;
        carry.acc_distance = 0;
        carry.map_points.windows.clear();
        carry.map_points.kept = std::move(newer);
        state.buckets_indoor.clear();
        state.buckets_outdoor.clear();
        add_to_maps(state, carry.map_points.kept, window.poses[0].translation(), params);
        return update;
    }
    std::vector<Point3Di> placed = placed_points(intermediate_points, window.poses);
    add_to_maps(state, placed, window.poses[0].translation(), params);
    return update;
}
