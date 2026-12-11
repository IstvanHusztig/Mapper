#include "setting_list.h"

#include "toml_io.h"

#include <cstddef>

std::vector<SettingGroup> setting_list(OdometryConfig &config)
{
    const TomlIO io;
    std::vector<SettingGroup> groups;
    for (const auto &[section, names] : io.CATEGORIES)
    {
        if (section == "version_info" || section == "lidar_odometry_debug_info")
            continue;
        SettingGroup group{section, {}};
        for (const std::string &name : names)
        {
            if (const auto it = io.POINTERS.find(name); it != io.POINTERS.end())
                std::visit([&](auto member) { group.settings.push_back({name, &(config.*member)}); }, it->second);
            else if (const auto angle = io.MOTION_MODEL_CORRECTION_POINTERS.find(name); angle != io.MOTION_MODEL_CORRECTION_POINTERS.end())
                group.settings.push_back({name, &(config.motion_model_correction.*(angle->second))});
        }
        if (!group.settings.empty())
            groups.push_back(std::move(group));
    }
    const auto add_grid = [&](const char *section, NdtGridParameters &grid) {
        groups.push_back({section,
                          {{"resolution_X", &grid.resolution_X},
                           {"resolution_Y", &grid.resolution_Y},
                           {"resolution_Z", &grid.resolution_Z},
                           {"bounding_box_extension", &grid.bounding_box_extension}}});
    };
    add_grid("in_out_params_indoor", config.in_out_params_indoor);
    add_grid("in_out_params_outdoor", config.in_out_params_outdoor);
    return groups;
}

std::vector<std::string> changed_settings(OdometryConfig a, OdometryConfig b)
{
    const std::vector<SettingGroup> before = setting_list(a), after = setting_list(b);
    std::vector<std::string> changed;
    for (std::size_t g = 0; g < before.size(); g++)
        for (std::size_t k = 0; k < before[g].settings.size(); k++)
            if (std::visit([](auto *x, auto *y) {
                    if constexpr (std::is_same_v<decltype(x), decltype(y)>)
                        return *x != *y;
                    else
                        return true; // never: the same setting
                }, before[g].settings[k].value, after[g].settings[k].value))
                changed.push_back(before[g].settings[k].name);
    return changed;
}
