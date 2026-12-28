#pragma once

// The adapter that reads one saved result for the report of one run (per-term-probes, design D26, 11.4; run_result.h): the
// folder's own window_features.csv and window_terms.csv (a replay's prefixed tables beside them are not taken) or, for a
// run without the per-term table, the windows of its record; the folder's own parameters file and log unless others are
// named; and the final trajectory from each chunk's trajectory_lio_<n>.csv placed by session_poses.mrp.

#include "run_result.h"

#include <filesystem>
#include <optional>
#include <string>

// Throws std::runtime_error naming the file and what is wrong: neither a feature table (a run made with the per-term table
// option writes it) nor a window record, no parameters file, rows of more than one invocation (window numbers not increasing, or per-term rows of windows the
// feature table lacks), an unreadable parameters file, log or trajectory, no trajectory. A result without the per-term
// rows is read, with them named in not_recorded.
RunResult read_run_result(const std::filesystem::path &folder, const std::optional<std::filesystem::path> &params = std::nullopt,
                          const std::optional<std::filesystem::path> &log = std::nullopt);

// the last by its date-time of the files a run names <prefix><version>_<date-time><extension> in its result folder (not
// by the whole name: 27.1a would come after 27.1)
std::optional<std::filesystem::path> newest_run_file(const std::filesystem::path &folder, const std::string &prefix, const std::string &extension);

// session_poses.mrp and the chunks' trajectory files of a result folder, as saved (poses in the chunk). Throws
// std::runtime_error when a file cannot be read or a chunk's trajectory file is missing.
std::vector<ResultChunk> read_result_chunks(const std::filesystem::path &folder);
