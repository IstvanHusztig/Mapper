#include "reference_map_step.h"

#include "holdout.h"
#include "ndt_map.h"

void seed_map(OdometryState &state, const OdometryConfig &params)
{
    auto pp = state.initial_points;
    remove_held_out(pp, params.holdout_block_s);
    for (int i = 0; i < pp.size(); i++)
        pp[i].point = state.m_g * pp[i].point;

    update_rgd(params.in_out_params_indoor, state.buckets_indoor, pp, state.m_g.translation(), params.use_exact_ndt_bucket_statistics);

    if (params.ablation_study_use_hierarchical_rgd){
        update_rgd(params.in_out_params_outdoor, state.buckets_outdoor, pp, state.m_g.translation(), params.use_exact_ndt_bucket_statistics);
    }
}

bool add_window_to_map(const std::vector<Point3Di> &intermediate_points, const Window &window, WindowLoopCarry &carry,
                       OdometryState &state, const OdometryConfig &params)
{
    std::vector<Point3Di> placed = intermediate_points;
    for (Point3Di &p : placed)
        p.point = window.poses[p.index_pose] * p.point;
    carry.points_global.insert(carry.points_global.end(), placed.begin(), placed.end());

    const bool rebuild = carry.acc_distance > params.sliding_window_trajectory_length_threshold;
    if (rebuild)
    {
        carry.map_rebuilds++;
        state.buckets_indoor.clear();
        state.buckets_outdoor.clear();

        std::vector<Point3Di> points_global_new;
        points_global_new.reserve(carry.points_global.size() / 2 + 1);
        for (int k = carry.points_global.size() / 2; k < carry.points_global.size(); k++)
            points_global_new.emplace_back(carry.points_global[k]);

        carry.acc_distance = 0;
        carry.points_global = points_global_new;

        // decimate (decimate() returns the reduced cloud; its result used to be discarded)
        if (params.decimation > 0){
            carry.points_global = decimate(carry.points_global, params.decimation, params.decimation, params.decimation);
        }

        update_rgd(params.in_out_params_indoor, state.buckets_indoor, carry.points_global, window.poses[0].translation(), params.use_exact_ndt_bucket_statistics);
        if (params.ablation_study_use_hierarchical_rgd)
        {
            update_rgd(params.in_out_params_outdoor, state.buckets_outdoor, carry.points_global, window.poses[0].translation(), params.use_exact_ndt_bucket_statistics);
        }
    }
    else
    {
        update_rgd(params.in_out_params_indoor, state.buckets_indoor, placed, window.poses[0].translation(), params.use_exact_ndt_bucket_statistics);
        if (params.ablation_study_use_hierarchical_rgd)
        {
            update_rgd(params.in_out_params_outdoor, state.buckets_outdoor, placed, window.poses[0].translation(), params.use_exact_ndt_bucket_statistics);
        }
    }
    return rebuild;
}
