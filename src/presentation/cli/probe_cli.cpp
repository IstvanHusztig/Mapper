#include "cli.h"
#include "probe_registry.h"
#include "probe_rows_csv.h"

#include <iostream>
#include <string>
#include <vector>

int run_probe(int argc, char *argv[])
{
    std::vector<std::string> args(argv + 2, argv + argc);
    return run_probe_command(args, [](const std::string &input) { return load_probe_input(input); }, std::cout, std::cerr);
}
