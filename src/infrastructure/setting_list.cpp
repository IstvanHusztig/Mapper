#include "setting_list.h"

#include "toml_io.h"

#include <cmath>
#include <cstddef>
#include <stdexcept>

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

bool set_setting_from_text(OdometryConfig &config, const std::string &name, const std::string &text, std::string &why)
{
    for (SettingGroup &group : setting_list(config))
        for (Setting &setting : group.settings)
        {
            if (setting.name != name)
                continue;
            const auto number = [&](bool whole, double &out)
            {
                try
                {
                    std::size_t used = 0;
                    out = std::stod(text, &used);
                    return used == text.size() && std::isfinite(out) && (!whole || (out == std::floor(out) && text.find_first_of(".eE") == std::string::npos));
                }
                catch (const std::exception &)
                {
                    return false;
                }
            };
            double v = 0.0;
            if (auto *b = std::get_if<bool *>(&setting.value))
            {
                if (text != "true" && text != "false")
                {
                    why = name + " is a bool (true or false), not '" + text + "'";
                    return false;
                }
                **b = text == "true";
            }
            else if (auto *i = std::get_if<int *>(&setting.value))
            {
                if (!number(true, v))
                {
                    why = name + " is a whole number, not '" + text + "'";
                    return false;
                }
                **i = static_cast<int>(v);
            }
            else if (auto *d = std::get_if<double *>(&setting.value))
            {
                if (!number(false, v))
                {
                    why = name + " is a number, not '" + text + "'";
                    return false;
                }
                **d = v;
            }
            else
                *std::get<std::string *>(setting.value) = text;
            return true;
        }
    why = "'" + name + "' is not a setting of the parameters file";
    return false;
}
