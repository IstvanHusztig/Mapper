#include "cli.h"
#include "probe_registry.h"
#include "report_command.h"
#include "run_result_folder.h"
#include "probe_rows_csv.h"

#include <iostream>
#include <string>
#include <vector>

int run_probe(int argc, char *argv[])
{
    std::vector<std::string> args(argv + 2, argv + argc);
    if (!args.empty() && args[0] == "report")
        return run_report_command(args, [](const auto &folder, const auto &params, const auto &log) { return read_run_result(folder, params, log); },
                                  std::cout, std::cerr);
    return run_probe_command(args, [](const std::string &input) { return load_probe_input(input); }, std::cout, std::cerr);
}
