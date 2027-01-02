#include "app_settings.h"

#include <odometry_config.h>
#include <toml.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <optional>
#include <sstream>
#include <string>
#include <system_error>
#include <utility>
#include <variant>

namespace fs = std::filesystem;

namespace
{
    // a file's name in UTF-8 for the log
    std::string shown(const fs::path &file)
    {
        const std::u8string name = file.u8string();
        return std::string(name.begin(), name.end());
    }

    // a colour in the file: #RRGGBB
    std::string colour_text(const std::array<float, 3> &c)
    {
        char text[8];
        const auto byte = [](float v) { return static_cast<int>(std::lround(std::clamp(v, 0.0f, 1.0f) * 255.0f)); };
        std::snprintf(text, sizeof(text), "#%02X%02X%02X", byte(c[0]), byte(c[1]), byte(c[2]));
        return text;
    }
    std::optional<std::array<float, 3>> parse_colour(const std::string &text)
    {
        if (text.size() != 7 || text[0] != '#' || text.find_first_not_of("0123456789abcdefABCDEF", 1) != std::string::npos)
            return std::nullopt;
        std::array<float, 3> c{};
        for (int k = 0; k < 3; k++)
            c[k] = static_cast<float>(std::strtol(text.substr(1 + 2 * k, 2).c_str(), nullptr, 16)) / 255.0f;
        return c;
    }

    // a number with its limits
    struct Number
    {
        float *value;
        float low, high;
    };
    struct Entry
    {
        const char *section, *name;
        std::variant<bool *, Number, ColourMode *, Shortcut *, std::array<float, 3> *, std::string *> value;
    };

    // every app setting as the file names it
    std::vector<Entry> entries(AppSettings &s)
    {
        ViewOptions &v = s.view;
        AnalysisOptions &a = s.analysis;
        std::vector<Entry> list = {{"view", "dark_theme", &v.dark},
                {"view", "point_cloud", &v.point_cloud},
                {"view", "trajectory", &v.trajectory},
                {"view", "view_cube", &v.view_cube},
                {"view", "map_axes", &v.map_axes},
                {"view", "colour_mode", &v.colour_mode},
                {"view", "point_size_px", Number{&v.point_size_px, 1.0f, 10.0f}},
                {"view", "hide_behind_surfaces", &v.hide_behind},
                {"view", "hide_gap_m", Number{&v.hide_gap_m, hide_gap_least_m, hide_gap_most_m}},
                {"view", "hide_margin_m", Number{&v.hide_margin_m, hide_margin_least_m, hide_margin_most_m}},
                {"view", "fill_surfaces", &v.fill_surfaces},
                {"view", "fold_colour_by", &v.folded.colour_by},
                {"view", "fold_display", &v.folded.display},
                {"view", "fold_surfaces", &v.folded.surfaces},
                {"view", "fold_tools", &v.folded.tools},
                {"view", "edge_shading", Number{&v.edge_shading, 0.0f, 1.0f}},
                {"panels", "run_panel_open", &s.run_panel_open},
                {"panels", "log_open", &s.log_open},
                {"panels", "log_height", Number{&s.log_height, 80.0f, 600.0f}},
                {"files", "log_file", &s.log_file},
                {"downloader", "host", &s.downloader.host},
                {"downloader", "user", &s.downloader.user},
                {"downloader", "destination", &s.downloader.destination},
                {"downloader", "known_keys", &s.downloader.known_keys},
                {"analysis", "window_terms", &a.window_terms},
                {"analysis", "window_record", &a.window_record},
                {"analysis", "window_verdicts", &a.window_verdicts},
                {"analysis", "window_noise", &a.window_noise},
                {"analysis", "window_diagnostics", &a.window_diagnostics},
                {"analysis", "weak_axis_diagnostics", &a.weak_axis_diagnostics},
                {"analysis", "iteration_convergence", &a.iteration_convergence},
                {"analysis", "stage_timing", &a.stage_timing},
                {"result_view", "overview_finest_cm", Number{&s.result_view.overview_finest_cm, 2.0f, 20.0f}},
                {"result_view", "overview_coarsest_cm", Number{&s.result_view.overview_coarsest_cm, 0.0f, 20.0f}},
                {"result_view", "marked_full_density", &s.result_view.marked_full_density},
                {"result_view", "spot_near_m", Number{&s.result_view.spot_near_m, 1.0f, 100.0f}},
                {"result_view", "spot_detail_m", Number{&s.result_view.spot_detail_m, 0.5f, 20.0f}},
                {"result_view", "place_marker_colour", &s.result_view.place_marker_colour},
                {"result_view", "section_colour", &s.result_view.section_colour}};
        for (std::size_t a = 0; a < action_count; a++)
            list.push_back({"shortcuts", action_name(static_cast<Action>(a)), &s.shortcuts.keys[a]});
        return list;
    }

    const std::pair<const char *, ColourMode> colour_modes[] = {{"height", ColourMode::Height}, {"x", ColourMode::X}, {"y", ColourMode::Y},
                                                                {"reflectivity", ColourMode::Reflectivity}, {"time", ColourMode::Time}, {"distance", ColourMode::Distance},
                                                                {"normalized reflectivity", ColourMode::NormalizedReflectivity}};

    bool read_bool(const toml::node &node, bool &on)
    {
        if (!node.is_boolean())
            return false;
        on = *node.value<bool>();
        return true;
    }

    // clamped to the setting's range
    bool read_number(const toml::node &node, const Number &number)
    {
        const std::optional<double> value = node.is_number() ? node.value<double>() : std::nullopt;
        if (!value || !std::isfinite(*value))
            return false;
        *number.value = static_cast<float>(std::clamp(*value, static_cast<double>(number.low), static_cast<double>(number.high)));
        return true;
    }

    // a value given as text: a colour, a shortcut or a colour mode
    bool read_text(const std::string &text, const Entry &entry)
    {
        if (std::string *const *words = std::get_if<std::string *>(&entry.value))
        {
            **words = text;
            return true;
        }
        if (std::array<float, 3> *const *colour = std::get_if<std::array<float, 3> *>(&entry.value))
        {
            const std::optional<std::array<float, 3>> read = parse_colour(text);
            if (read)
                **colour = *read;
            return read.has_value();
        }
        if (Shortcut *const *shortcut = std::get_if<Shortcut *>(&entry.value))
        {
            const std::optional<Shortcut> read = parse_shortcut(text);
            if (read)
                **shortcut = *read;
            return read.has_value();
        }
        const auto mode = std::find_if(std::begin(colour_modes), std::end(colour_modes), [&](const auto &m) { return text == m.first; });
        if (mode == std::end(colour_modes))
            return false;
        *std::get<ColourMode *>(entry.value) = mode->second;
        return true;
    }

    // false if the node isn't a value of this setting
    bool read(const toml::node &node, const Entry &entry)
    {
        if (bool *const *on = std::get_if<bool *>(&entry.value))
            return read_bool(node, **on);
        if (const Number *number = std::get_if<Number>(&entry.value))
            return read_number(node, *number);
        const std::optional<std::string> text = node.value<std::string>();
        return text && read_text(*text, entry);
    }
}

OdometryConfig with_analysis(const OdometryConfig &config, const AnalysisOptions &analysis, std::vector<std::string> *ignored)
{
    OdometryConfig run = config;
    const auto set = [&](const char *name, bool &value, bool on) {
        if (value && !on && ignored)
            ignored->push_back(name);
        value = on;
    };
    set("log_window_terms", run.log_window_terms, analysis.window_terms);
    set("write_window_record", run.write_window_record, analysis.window_record);
    set("log_window_verdict", run.log_window_verdict, analysis.window_verdicts);
    set("log_window_noise", run.log_window_noise, analysis.window_noise);
    set("log_window_diagnostics", run.log_window_diagnostics, analysis.window_diagnostics);
    set("log_weak_axis_diagnostics", run.log_weak_axis_diagnostics, analysis.weak_axis_diagnostics);
    set("log_iteration_convergence", run.log_iteration_convergence, analysis.iteration_convergence);
    set("log_stage_timing", run.log_stage_timing, analysis.stage_timing);
    set("save_calibration_validation", run.save_calibration_validation, false);
    set("save_odometry_snapshot", run.save_odometry_snapshot, false);
    set("capture_loop_closure", run.capture_loop_closure, false);
    bool tries = run.capture_loop_closure_max_tries > 0;
    set("capture_loop_closure_max_tries", tries, false);
    run.capture_loop_closure_max_tries = 0;
    bool windows = run.capture_windows_from_s >= 0.0 && run.capture_windows_to_s >= run.capture_windows_from_s;
    set("capture_windows_from_s", windows, false);
    run.capture_windows_from_s = run.capture_windows_to_s = -1.0;
    return run;
}

fs::path app_settings_file()
{
#ifdef _WIN32
    const wchar_t *const folder = _wgetenv(L"APPDATA");
    return folder && *folder ? fs::path(folder) / "dMapper" / "app_settings.toml" : fs::path();
#else
    const char *const home = std::getenv("HOME");
    return home && *home ? fs::path(home) / ".config" / "dMapper" / "app_settings.toml" : fs::path();
#endif
}

fs::path log_file_path(const AppSettings &settings)
{
    if (!settings.log_file.empty())
        return fs::path(std::u8string(settings.log_file.begin(), settings.log_file.end()));
    const fs::path folder = app_settings_file();
    return folder.empty() ? fs::path() : folder.parent_path() / "gui_log.txt";
}

namespace
{
    using FromFile = std::array<bool, action_count>; // the shortcuts the file set (the rest keep their defaults)

    // one value of the file; a name that is no setting or a value it can't have is named and ignored
    void read_value(const std::string &section, const std::string &name, const toml::node &value, const std::vector<Entry> &known,
                    AppSettings &settings, FromFile &from_file, Logger &logger)
    {
        const auto entry = std::find_if(known.begin(), known.end(), [&](const Entry &e) { return section == e.section && name == e.name; });
        if (entry == known.end())
            log_warning(logger) << "App settings: '" << name << "' in [" << section << "] is not a setting (ignored)";
        else if (!read(value, *entry))
            log_warning(logger) << "App settings: '" << name << "' in [" << section << "] has a value it can't have (ignored)";
        else if (Shortcut *const *shortcut = std::get_if<Shortcut *>(&entry->value))
            from_file[static_cast<std::size_t>(*shortcut - settings.shortcuts.keys.data())] = true;
    }

    // every [section] of the file into the settings; throws for a file that is no TOML
    FromFile read_tables(std::istream &in, AppSettings &settings, Logger &logger)
    {
        FromFile from_file{};
        const std::vector<Entry> known = entries(settings);
        for (const auto &[section, node] : toml::parse(in))
        {
            const toml::table *const table = node.as_table();
            if (!table)
            {
                log_warning(logger) << "App settings: '" << section.str() << "' is not a setting (ignored)";
                continue;
            }
            for (const auto &[name, value] : *table)
                read_value(std::string(section.str()), std::string(name.str()), value, known, settings, from_file, logger);
        }
        return from_file;
    }

    // one key, one action (master review of d9b8cb4c: a file edited by hand, or one from before an action was added): the
    // action the file gave the key keeps it and a default loses it; set by the file for both, the first keeps it (master
    // review of 8166caf8: `orthographic = "Z"` alone lost Z to the reset's default)
    void one_action_per_key(Shortcuts &shortcuts, const FromFile &from_file, Logger &logger)
    {
        for (std::size_t a = 0; a < action_count; a++)
            for (std::size_t b = 0; b < a; b++)
            {
                if (shortcuts.keys[a].key.empty() || !(shortcuts.keys[a] == shortcuts.keys[b]))
                    continue;
                const std::size_t loser = from_file[a] && !from_file[b] ? b : a;
                const std::size_t keeper = loser == a ? b : a;
                log_warning(logger) << "App settings: " << shortcut_text(shortcuts.keys[a]) << " is the shortcut of both '" << action_name(static_cast<Action>(b))
                                    << "' and '" << action_name(static_cast<Action>(a)) << "': kept for '" << action_name(static_cast<Action>(keeper))
                                    << "', '" << action_name(static_cast<Action>(loser)) << "' has none";
                shortcuts.keys[loser] = Shortcut{};
                if (loser == a)
                    break;
            }
    }
}

AppSettings load_app_settings(const fs::path &file, Logger &logger)
{
    AppSettings settings;
    std::error_code error;
    if (file.empty() || !fs::exists(file, error))
        return settings;
    FromFile from_file{};
    try
    {
        std::ifstream in(file, std::ios::binary);
        if (!in)
        {
            log_warning(logger) << "App settings: '" << shown(file) << "' can't be read (using the defaults)";
            return settings;
        }
        from_file = read_tables(in, settings, logger);
    }
    catch (const std::exception &e)
    {
        log_warning(logger) << "App settings: '" << shown(file) << "' can't be read: " << e.what() << " (using the defaults)";
        return {};
    }
    one_action_per_key(settings.shortcuts, from_file, logger);
    return settings;
}

bool save_app_settings(const fs::path &file, const AppSettings &settings, Logger &logger)
{
    if (file.empty())
        return false;
    AppSettings copy = settings;
    toml::table sections;
    for (const Entry &entry : entries(copy))
    {
        toml::table &section = *sections.insert(entry.section, toml::table{}).first->second.as_table();
        if (bool *const *on = std::get_if<bool *>(&entry.value))
            section.insert(entry.name, **on);
        else if (const Number *number = std::get_if<Number>(&entry.value))
            section.insert(entry.name, static_cast<double>(*number->value));
        else if (Shortcut *const *shortcut = std::get_if<Shortcut *>(&entry.value))
            section.insert(entry.name, shortcut_text(**shortcut));
        else if (std::array<float, 3> *const *colour = std::get_if<std::array<float, 3> *>(&entry.value))
            section.insert(entry.name, colour_text(**colour));
        else if (std::string *const *words = std::get_if<std::string *>(&entry.value))
            section.insert(entry.name, **words);
        else
            for (const auto &[name, mode] : colour_modes)
                if (mode == *std::get<ColourMode *>(entry.value))
                    section.insert(entry.name, name);
    }
    // a whole file or none: written beside it, then put in its place
    fs::path temporary = file;
    temporary += ".tmp";
    std::error_code error;
    fs::create_directories(file.parent_path(), error);
    bool written = false;
    {
        std::ofstream out(temporary, std::ios::binary);
        out << "# dMapper's window: what it looked like and its analysis options. Written by dMapper.\n" << sections << "\n";
        out.close();
        written = !out.fail();
    }
    error.clear();
    if (written)
        fs::rename(temporary, file, error);
    if (!written || error)
    {
        log_warning(logger) << "App settings: '" << shown(file) << "' couldn't be written";
        return false;
    }
    return true;
}

OverviewDensity overview_density_of(const ResultViewOptions &options)
{
    constexpr double full_m = 0.001;
    const double coarsest_m = std::max(full_m, options.overview_coarsest_cm / 100.0);
    return {std::min(coarsest_m, options.overview_finest_cm / 100.0), coarsest_m};
}
