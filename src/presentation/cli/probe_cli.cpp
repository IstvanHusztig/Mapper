#include "cli.h"
#include "probe_registry.h"
#include "report_command.h"
#include "run_result_folder.h"
#include "probe_rows_csv.h"
#include "replay_diff.h"
#include "replay_poses_csv.h"

#include <filesystem>

#include <iostream>
#include <string>
#include <vector>

int run_probe(int argc, char *argv[])
{
    std::vector<std::string> args(argv + 2, argv + argc);
    if (!args.empty() && args[0] == "report")
        return run_report_command(args, [](const auto &folder, const auto &params, const auto &log) { return read_run_result(folder, params, log); },
                                  std::cout, std::cerr);
    if (!args.empty() && args[0] == "diff")
        return run_replay_diff_command(
            args,
            [](const std::string &file, std::vector<ReplayWindowPoses> &poses, std::vector<ProbeRow> &rows, std::string &why)
            {
                if (!read_replay_poses(file, poses, why))
                    return false;
                // the per-term rows beside the poses: <prefix>probe_rows.csv (none: the sources and the scale's ratios are not compared)
                std::string name = std::filesystem::path(file).filename().string();
                const std::string suffix = "window_poses.csv";
                if (name.size() >= suffix.size() && name.compare(name.size() - suffix.size(), suffix.size(), suffix) == 0)
                {
                    const std::string prefix = name.substr(0, name.size() - suffix.size());
                    const std::filesystem::path folder = std::filesystem::path(file).parent_path();
                    const std::filesystem::path rows_file = folder / (prefix + "probe_rows.csv");
                    if (std::filesystem::is_regular_file(rows_file))
                        rows = load_probe_input(rows_file);
                    // the velocities it was given and handed on: <prefix>window_features.csv (none: the diff says NOT MEASURED)
                    const std::filesystem::path features_file = folder / (prefix + "window_features.csv");
                    std::string ignored;
                    if (std::filesystem::is_regular_file(features_file))
                        read_replay_velocities(features_file, poses, ignored);
                }
                return true;
            },
            std::cout, std::cerr);
    return run_probe_command(args, [](const std::string &input) { return load_probe_input(input); }, std::cout, std::cerr);
}
