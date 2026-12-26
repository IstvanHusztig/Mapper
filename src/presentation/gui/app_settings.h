#pragma once

// The GUI's own settings, kept between two starts (presentation layer). None of them can change a result's map; those
// that can are the run settings (OdometryConfig) of the parameter file. The command line doesn't read them.

#include "shortcuts.h"
#include "view_input.h"

#include <run_reporting.h>

#include <array>
#include <filesystem>
#include <string>
#include <vector>

struct OdometryConfig;

// what a GUI run also computes to look into it; the trajectory and the clouds are the same with each on or off
struct AnalysisOptions
{
    bool window_terms = false; // the per-term table, saved with the result
    bool window_record = true; // the record of the run (a replay can start at any window), saved with the result
    bool window_verdicts = false;
    bool window_noise = false;
    bool window_diagnostics = false;
    bool weak_axis_diagnostics = false; // slow: about 1 s per weak window
    bool iteration_convergence = false;
    bool stage_timing = false;

    bool operator==(const AnalysisOptions &) const = default;
};

// A run's settings with these diagnostics instead of the parameter file's; what only the command line can do (captures,
// snapshot, calibration preview) is off. ignored: the names of the settings it switched off.
OdometryConfig with_analysis(const OdometryConfig &config, const AnalysisOptions &analysis, std::vector<std::string> *ignored = nullptr);

// how an opened result is shown (per-term-probes design D28); for the next opening
struct ResultViewOptions
{
    // the overview's grids, thinned by shape (D28; provisional until the user's look); equal: a uniform grid
    float overview_finest_cm = 2.5f;      // lines, small objects, creases, rims
    float overview_coarsest_cm = 2.0f;    // the inside of large flat surfaces (the user, 2026-12-18); 0: full density
    // the overview's most points and the marked sections' limit are this machine's, measured (free memory, the frame's
    // time; the user, 2026-12-17), not settings
    // full density for the sections marked for analysis (the user, 2026-12-15), drawn whole in every frame with the overview
    bool marked_full_density = true;
    // a spot's passes (10.4, D35): the walk within this distance of it
    float spot_near_m = 10.0f;
    // and of each pass only the points within this distance of the spot at full density (the user, 2026-12-17: 1.5 m)
    float spot_detail_m = 1.5f;
    // the places' rings and numbers on the map (the user, 2026-12-16: dark red), red, green and blue in [0, 1]
    std::array<float, 3> place_marker_colour{140.0f / 255.0f, 0.0f, 0.0f}; // #8C0000, whole bytes: the file keeps it exactly
    // the sections the user marked: their part of the trajectory, ring and number (the user, 2026-12-16: blue)
    std::array<float, 3> section_colour{47.0f / 255.0f, 111.0f / 255.0f, 224.0f / 255.0f}; // #2F6FE0

    bool operator==(const ResultViewOptions &) const = default;
};
// The grids an overview is built with. The coarsest one is the density the user sets: below the finest it takes the
// finest along, and 0 is full density (one point per millimetre, finer than the sensor measures).
struct OverviewDensity
{
    double finest_m = 0.0, coarsest_m = 0.0;
};
OverviewDensity overview_density_of(const ResultViewOptions &options);

// the Downloader's last login and where the scans go (change scan-downloader); never its password
struct DownloaderSettings
{
    std::string host, user, destination;
    std::string known_keys; // of the dLidars connected to before (downloader_tab.h)
    bool operator==(const DownloaderSettings &) const = default;
};

struct AppSettings
{
    ViewOptions view;
    AnalysisOptions analysis;
    ResultViewOptions result_view;
    Shortcuts shortcuts; // the keys, changed in the Settings window (the user, 2026-12-15)
    bool run_panel_open = true;
    bool log_open = true;
    float log_height = 170.0f; // at a screen's scale of 1
    // the window's log as a file (the user, 2026-12-17), UTF-8; empty: gui_log.txt beside the app settings
    std::string log_file;
    DownloaderSettings downloader;

    bool operator==(const AppSettings &) const = default;
};

// app_settings.toml in the user's application-data folder; empty if there is none
std::filesystem::path app_settings_file();
// the file the window's log goes to: the setting's, else gui_log.txt beside the app settings; empty if neither
std::filesystem::path log_file_path(const AppSettings &settings);
// The defaults, with what the file gives. Nothing is wrong with a missing file; anything else it can't use is logged.
AppSettings load_app_settings(const std::filesystem::path &file, Logger &logger);
// false, with a log message, if it couldn't be written
bool save_app_settings(const std::filesystem::path &file, const AppSettings &settings, Logger &logger);
