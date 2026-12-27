#include "setting_list.h"

#include "setting_rules.h"

#include <cmath>
#include <cstddef>
#include <stdexcept>

std::vector<SettingGroup> setting_list(OdometryConfig &config)
{
    std::vector<SettingGroup> groups;
    for (const SettingSection &section : setting_sections())
    {
        if (!section.in_editor)
            continue;
        SettingGroup group{section.name, {}};
        for (const SettingRule &rule : section.settings)
            std::visit([&](auto member)
                       {
                           if constexpr (std::is_same_v<decltype(member), double TaitBryanPose::*>)
                               group.settings.push_back({rule.name, &(config.motion_model_correction.*member)});
                           else if constexpr (requires { config.*member; })
                               group.settings.push_back({rule.name, &(config.*member)});
                       },
                       rule.member);
        groups.push_back(std::move(group));
    }
    const auto add_grid = [&](const char *section, NdtGridParameters &grid)
    {
        SettingGroup group{section, {}};
        for (const GridSettingRule &rule : grid_setting_rules())
            if (const auto *member = std::get_if<double NdtGridParameters::*>(&rule.member); member && rule.description)
                group.settings.push_back({rule.name, &(grid.**member)});
        groups.push_back(std::move(group));
    };
    add_grid("in_out_params_indoor", config.in_out_params_indoor);
    add_grid("in_out_params_outdoor", config.in_out_params_outdoor);
    return groups;
}

std::string setting_description(const std::string &name)
{
    const char *text = nullptr;
    if (const SettingRule *rule = find_setting(name))
        text = rule->description;
    else if (const GridSettingRule *grid = find_grid_setting(name))
        text = grid->description;
    return text ? text : "";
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
