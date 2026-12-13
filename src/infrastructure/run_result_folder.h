#pragma once

// The adapter that reads one saved result for the report of one run (per-term-probes, design D26; run_result.h): the
// folder's own window_features.csv and window_terms.csv (a replay's prefixed tables beside them are not taken), the
// parameters file and the log named on the command line, and the final trajectory from each chunk's
// trajectory_lio_<n>.csv placed by session_poses.mrp.

#include "run_result.h"

#include <filesystem>
#include <optional>

// Throws std::runtime_error naming the file and what is wrong: no feature table (a run made with the per-term table
// option writes it), rows of more than one invocation (window numbers not increasing, or per-term rows of windows the
// feature table lacks), an unreadable parameters file, log or trajectory, no trajectory. A result without the per-term
// rows is read, with them named in not_recorded.
RunResult read_run_result(const std::filesystem::path &folder, const std::filesystem::path &params,
                          const std::optional<std::filesystem::path> &log = std::nullopt);

// session_poses.mrp and the chunks' trajectory files of a result folder, as saved (poses in the chunk). Throws
// std::runtime_error when a file cannot be read or a chunk's trajectory file is missing.
std::vector<ResultChunk> read_result_chunks(const std::filesystem::path &folder);
