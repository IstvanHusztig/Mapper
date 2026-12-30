#include "settings_refusals.h"

#include "passage_portions.h"

#include <sstream>

namespace
{
void refuse_reflectivity(const OdometryConfig &config, std::vector<std::string> &out)
{
    const std::string &response = config.reflectivity_response;
    if (response != "cosine" && response != "fitted")
        out.push_back("reflectivity_response = '" + response + "': it must be 'cosine' or 'fitted'");
    if (response == "fitted" && config.reflectivity_range_k != 0.0)
        out.push_back("reflectivity_response = 'fitted' refuses a reflectivity_range_k other than 0: it measures the range's part itself");
}

void refuse_passage_fit(const OdometryConfig &config, SettingsUse use, std::vector<std::string> &out)
{
    if (!config.use_passage_fit)
        return;

    // the passage stage (use_passage_fit): the settings the accepted result of tools/passage_chain.py was made with
    if (!config.use_loop_closure)
        out.push_back("use_passage_fit needs use_loop_closure = true: the passage stage runs after the loop closure, on its trajectory");
    if (!config.loop_closure_skip_blind_edges)
        out.push_back("use_passage_fit needs loop_closure_skip_blind_edges = true: the stage starts from the loop closure's trajectory, "
                      "which loop edges in a blind stretch must not have pulled along it (change loop-edges-blind-stretch)");
    if (!config.loop_closure_odometry_from_readings)
        out.push_back("use_passage_fit needs loop_closure_odometry_from_readings = true: without it the loop closure refuses "
                      "loop_closure_skip_blind_edges and does not run, and the stage would start from the bare odometry (R53)");
    if (config.loop_closure_fine_time_placement)
        out.push_back("use_passage_fit refuses loop_closure_fine_time_placement = true: the passage stage's stations place the blind "
                      "stretches, and the two have never run together");
    if (config.use_consistency)
        out.push_back("use_passage_fit refuses use_consistency = true: the consistency pass has never run after the passage stage");
    if (config.use_gyro_bias_estimation)
        out.push_back("use_passage_fit refuses use_gyro_bias_estimation = true: the accepted result was made with the gyro bias taken "
                      "from the rests (gyro_bias_from_rests) and the running estimate off");
    if (use == SettingsUse::Run && !config.gyro_bias_from_rests)
        out.push_back("use_passage_fit needs gyro_bias_from_rests = true: the accepted result was made with the gyro bias taken from "
                      "the rests at the start and the end of the recording");
    // the rest of the walk is carried by the first and the last end_handle_s of a portion's range, which must lie in the
    // sound walk and not in the blind stretch; the listing caps the margin at portion_margin_max_s
    if (const PortionRule rule; !(config.passage_fit_margin_s >= rule.end_handle_s && config.passage_fit_margin_s <= rule.portion_margin_max_s))
    {
        std::ostringstream text;
        text << "passage_fit_margin_s = " << config.passage_fit_margin_s << ": it must be between " << rule.end_handle_s << " and "
             << rule.portion_margin_max_s << " s (the walk before and after a portion is held by its first and last " << rule.end_handle_s
             << " s, and a portion is never widened by more than " << rule.portion_margin_max_s << " s)";
        out.push_back(text.str());
    }
    const auto schedule = [&](const char *name, int updates)
    {
        if (updates < 1)
            out.push_back(std::string(name) + " = " + std::to_string(updates) +
                          ": every stage of the passage fit's schedule needs at least 1 update");
    };
    schedule("passage_fit_updates_whole", config.passage_fit_updates_whole);
    schedule("passage_fit_updates_capped", config.passage_fit_updates_capped);
    schedule("passage_fit_updates_damped", config.passage_fit_updates_damped);
}
} // namespace

namespace
{
    // the surface pattern's values must make a picture that is not too large, and a box to search (surface_pattern.h)
    void refuse_surface_pattern(const OdometryConfig &config, std::vector<std::string> &out)
    {
        if (!config.use_surface_pattern)
            return;
        if (!(config.surface_pattern_cell_m >= 0.05) || !(config.surface_pattern_search_m >= config.surface_pattern_cell_m) ||
            !(config.surface_pattern_search_m <= 2.0) || !(config.surface_pattern_floor_sigma_m > 0.0) || !(config.surface_pattern_min_range_m >= 0.0) ||
            !(config.surface_pattern_max_range_m > config.surface_pattern_min_range_m) || config.surface_pattern_reference_windows < 1)
            out.push_back("use_surface_pattern needs surface_pattern_cell_m of at least 0.05, surface_pattern_search_m between the cell and 2, "
                          "surface_pattern_floor_sigma_m above 0, surface_pattern_max_range_m above surface_pattern_min_range_m (at least 0) and "
                          "surface_pattern_reference_windows of at least 1");
    }
}

std::vector<std::string> settings_refusals(const OdometryConfig &config, SettingsUse use)
{
    std::vector<std::string> out;
    if (config.threshold_nr_poses < 2)
        out.push_back("threshold_nr_poses = " + std::to_string(config.threshold_nr_poses) + ": a window needs at least 2 nodes, a start and an end");
    if (!(config.window_settled_step_m >= 0.0))
        out.push_back("window_settled_step_m must be 0 (off) or above: a window stops once its steps are smaller");
    refuse_reflectivity(config, out);
    refuse_surface_pattern(config, out);
    refuse_passage_fit(config, use, out);
    return out;
}
