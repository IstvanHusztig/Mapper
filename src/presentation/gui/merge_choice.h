#pragma once
// What the Merge dialog offers and says (change merge-two-clouds), without ImGui: the results open in tabs with their
// merging spots, the choice of two clouds and two pairs, and whether they can be merged.

#include "cloud_merger.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

struct MergeSpot
{
    std::string id, title;
    Eigen::Vector3d at = Eigen::Vector3d::Zero(); // in its result's map
};

// a result open in a tab
struct MergeCloud
{
    std::uint64_t tab = 0;
    std::string name;
    std::filesystem::path folder;
    std::vector<MergeSpot> spots;
};

struct MergeChoice
{
    std::array<std::uint64_t, 2> tabs{};                 // cloud 1 and cloud 2; 0: none
    std::array<std::array<std::string, 2>, 2> spots;     // [pair][cloud]: the spot's id; empty: none
    std::array<std::array<std::string, 2>, 2> suggested; // the spots as settle filled them: one that differs is the user's
};

// What is gone from the open results leaves the choice, and what the user did not choose is filled: the first two clouds;
// spots of the same name in both as a pair (the user, 2026-12-25), then each cloud's first spots left, in their order
void settle(MergeChoice &choice, const std::vector<MergeCloud> &clouds);
const MergeCloud *cloud_of(const std::vector<MergeCloud> &clouds, std::uint64_t tab);

struct MergeReady
{
    std::optional<MergeAsk> ask; // none: it cannot be merged like this
    bool warning = false;        // the words are one
    std::string words;           // whether the pairs agree, or what is missing
};
MergeReady merge_ready(const MergeChoice &choice, const std::vector<MergeCloud> &clouds);

// what a merge that is going does now
std::string merge_step_words(const MergeState &state);

// why "Merge cloud..." cannot be opened; empty: it can
std::string merge_blocked(std::size_t results_open);

// what the fit found, in words, and what to look at (each empty: nothing in particular)
struct FitWords
{
    std::string found, warning;
    std::string pairing; // when the pairs were not as marked, or cannot be told; the latter is a warning too
};
FitWords fit_words(const cloud_merge::MergeFit &fit, cloud_merge::Pairing pairing);
