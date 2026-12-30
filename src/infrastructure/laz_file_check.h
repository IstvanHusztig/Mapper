#pragma once

#include <filesystem>

// True if a LAS or LAZ file ends before its points start: LASzip aborts the whole program on such a file instead of
// reporting an error, so every reader asks this before it opens one. A file that is no LAS file at all, or that can't be
// read, gives false: LASzip refuses those itself.
bool laz_ends_before_its_points(const std::filesystem::path &file);
