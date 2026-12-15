#pragma once

// The overview saved in a result (per-term-probes 10.2b, design D28): <result>/overview/overview.bin, written by the
// result view's first opening and read by the later ones instead of the chunk clouds. Binary, in the machine's byte
// order. It holds the key it was built with (the grids, the cap, the shape rule's version and constants, each chunk
// cloud's size and time); a file with another key, of another format or damaged is not used, and the overview is
// built again.

#include "saved_result.h"

#include <filesystem>
#include <optional>
#include <string>

std::filesystem::path overview_file_path(const std::filesystem::path &result_folder);

// written to a temporary file next to it and renamed, so a reader never sees half a file; false with `why`
bool write_overview_file(const std::filesystem::path &file, const OverviewKey &key, const SavedOverview &overview, std::string &why);

// empty with `why` when the file is missing, of another format or key, or damaged
std::optional<SavedOverview> read_overview_file(const std::filesystem::path &file, const OverviewKey &key, std::string &why);
