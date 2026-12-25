#pragma once

// Two saved results joined into one result folder (change merge-two-clouds, design D4): the first one's files as they are,
// the second one's chunks numbered on after them, moved by one rigid move and with its times after the first one's. The
// folder opens, is marked, exported and merged again as any other; the two results are only read.

#include "cloud_merge.h"
#include "place_notes.h"
#include "run_reporting.h"
#include "window_record.h"

#include <atomic>
#include <cstddef>
#include <filesystem>
#include <functional>
#include <string>

struct MergeRequest
{
    std::filesystem::path first, second; // the result folders
    std::filesystem::path out;           // the merged one, made here; it must not be there yet
    cloud_merge::SpotPairs pairs;        // as marked, each in its own map
    cloud_merge::MergeFit fit;
};

inline constexpr double merge_gap_s = 60.0; // between the first result's last time and the second one's first
inline constexpr const char *merge_file_name = "merge.json";

// what the second one's nodes, points and marks are changed by
struct MergeShift
{
    Eigen::Affine3d move = Eigen::Affine3d::Identity();
    double time_s = 0.0;     // added to its times
    std::size_t windows = 0; // added to its window numbers
};

// the second list after the first one: its times, windows and spots shifted, the ids of the second one's marks new
PlaceNotes joined_notes(const PlaceNotes &first, const PlaceNotes &second, const MergeShift &shift);
// the second record's windows after the first one's
WindowRecord joined_record(const WindowRecord &first, const WindowRecord &second, const MergeShift &shift);

// Writes it beside `out` as <out>_running and renames it when it is whole; after a failure or a cancel nothing is left.
// Without the merged cloud where one of the two has none or their points have different fields (the log says the latter).
// progress: files written and to write. Throws std::runtime_error with the reason.
void write_merged_result(const MergeRequest &request, const std::atomic<bool> *cancel, const std::function<void(std::size_t done, std::size_t of)> &progress,
                         Logger &logger);

// The points of both results the fit needs, read chunk by chunk. progress: chunks read and to read. Throws
// std::runtime_error with the reason, also when `cancel` was set or one result has no points around its spots.
cloud_merge::Pieces read_merge_pieces(const std::filesystem::path &first, const std::filesystem::path &second, const cloud_merge::SpotPairs &pairs,
                                      const std::atomic<bool> *cancel, const std::function<void(std::size_t done, std::size_t of)> &progress);

// the next free <first result's parent folder>/merged_result_<n>
std::filesystem::path next_merged_result(const std::filesystem::path &first);
