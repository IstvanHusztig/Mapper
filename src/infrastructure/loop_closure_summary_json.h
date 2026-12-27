#pragma once

// The loop closure's block of the results file (dMapper_results_*.json, key "loop_closure"): written by
// FolderResultSink, read for the report by read_run_result.

#include "loop_closure_summary.h"

#include <nlohmann/json.hpp>

#include <filesystem>
#include <optional>
#include <string>

nlohmann::json loop_closure_summary_to_json(const LoopClosureSummary &summary);

// nothing when the file has no such block (a run without the loop closure, or a file of an older build); also when the
// file or the block can't be read, `why` then says so
std::optional<LoopClosureSummary> read_loop_closure_summary(const std::filesystem::path &results_file, std::string &why);
