#pragma once

// The report of one run as text or CSV (per-term-probes, design D26, task 9.5):
//   dMapper --probe report <result folder> [--params <file>] [--log <file>] [--top <n>] [--csv]
// The parameters file and the log are the folder's own unless others are named.
// Parts: 1 the run, 2 where (places to check and ranked observations), 3 the sentences (built with the result view,
// design D33: named here as not in this version), 4 what held and what pushed, 5 what the later stages did, 6 what the
// report could not measure and its scope. The file to send (design D27) is built with the result view (task 10.7).

#include "report_later.h"
#include "report_places.h"
#include "run_result.h"

#include <filesystem>
#include <functional>
#include <optional>
#include <ostream>
#include <string>
#include <vector>

struct RunReport
{
    const RunResult *result = nullptr;
    ReportPlaces places;
    std::vector<PlaceTerms> terms; // per displayed place, in the places' order
    LaterStages later;
    int top = 10;                  // places displayed (membership and ids never depend on it)
    std::vector<std::string> not_measured;
};

// The report's data from one result (the places rule of D34 with the run's own loop closure readings rule).
RunReport make_run_report(const RunResult &result, int top);

void print_run_report(const RunReport &report, std::ostream &out);
// one line per value: part,place,window,item,value,unit
void print_run_report_csv(const RunReport &report, std::ostream &out);

using RunResultLoader = std::function<RunResult(const std::filesystem::path &folder, const std::optional<std::filesystem::path> &params,
                                                const std::optional<std::filesystem::path> &log)>;

// args start with "report". Exit 0; 1 for an unreadable input; 2 for a wrong command line (nothing opened).
int run_report_command(const std::vector<std::string> &args, const RunResultLoader &load, std::ostream &out, std::ostream &err);

std::string report_usage();
