#include "setting_reach.h"

const char *setting_reach_name(SettingReach reach)
{
    switch (reach)
    {
    case SettingReach::replayable: return "replayable";
    case SettingReach::mixed: return "mixed (its effect is partly in the captured map or carried state)";
    case SettingReach::full_run: return "needs a full run";
    case SettingReach::later_stage: return "later stage (not in the odometry)";
    case SettingReach::no_effect: return "no effect on the odometry";
    }
    return "";
}

std::optional<SettingReach> setting_reach(const std::string &key)
{
    if (const SettingRule *rule = find_setting(key))
        return rule->reach;
    if (const GridSettingRule *rule = find_grid_setting(key))
        return rule->reach;
    return std::nullopt;
}

std::vector<std::string> keys_without_reach(const std::vector<std::string> &keys)
{
    std::vector<std::string> out;
    for (const std::string &k : keys)
        if (!setting_reach(k))
            out.push_back(k);
    return out;
}
