#include "settings_refusals.h"

std::vector<std::string> settings_refusals(const OdometryConfig &config, SettingsUse use)
{
    std::vector<std::string> out;
    // passage-fit-stage group 3 builds the gyro bias from the rests; until then a run with it on is refused here (the
    // load would fail too, but with the message of a recording that cannot be read)
    if (use == SettingsUse::Run && config.gyro_bias_from_rests && !GYRO_BIAS_FROM_RESTS_BUILT)
        out.push_back("gyro_bias_from_rests = true: the gyro bias from the rests is not built yet in this version");
    if (!config.use_passage_fit)
        return out;

    // the passage stage (use_passage_fit): the settings the accepted result of tools/passage_chain.py was made with
    if (!config.use_loop_closure)
        out.push_back("use_passage_fit needs use_loop_closure = true: the passage stage runs after the loop closure, on its trajectory");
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
    const auto schedule = [&](const char *name, int updates)
    {
        if (updates < 1)
            out.push_back(std::string(name) + " = " + std::to_string(updates) +
                          ": every stage of the passage fit's schedule needs at least 1 update");
    };
    schedule("passage_fit_updates_whole", config.passage_fit_updates_whole);
    schedule("passage_fit_updates_capped", config.passage_fit_updates_capped);
    schedule("passage_fit_updates_damped", config.passage_fit_updates_damped);
    return out;
}
