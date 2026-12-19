#pragma once
// A place to check of a saved result as one LAZ file for CloudCompare or another viewer (per-term-probes 10.6h; the
// user, 2026-12-18): every recorded point of it, read from the chunk clouds and nothing thinned, in the map's coordinates.

#include "full_density.h"

#include <array>
#include <atomic>
#include <cstddef>
#include <filesystem>
#include <functional>
#include <optional>
#include <string>
#include <vector>

struct PlaceExport
{
    std::filesystem::path result_folder;
    std::string name;                           // of the place, for the messages
    std::vector<std::array<double, 2>> ranges;  // a section's one, a spot's passes, on the recording's clock
    std::optional<SectionBall> ball;            // a spot: only the points around it
    std::filesystem::path file;                 // .laz, or .las for an uncompressed one
};

struct PlaceExported
{
    std::size_t points = 0;
    std::size_t empty_chunks = 0; // chunk clouds of its time that gave no point at all (missing files)
};

// The file's points carry the result's intensity (normalized, where the run normalized it), the time, and as LAS "point source ID" the number of the range they
// belong to (a spot's pass, from 1). Put in the file's place when complete, so a failed export
// leaves an older file as it was. progress: chunk clouds read and to read. Throws std::runtime_error with the reason:
// cancelled, more than most_points, no point there, one of the result's own clouds as the file, a write that failed.
PlaceExported export_place(const PlaceExport &place, std::size_t most_points, const std::atomic<bool> *cancel,
                           const std::function<void(std::size_t done, std::size_t of)> &progress);

// The file an export goes to, from the name a save dialog gave. A name that does not end in .laz or .las gets .laz
// ("wall", also "spot 1.5 m"). The dialog asked about the name as typed, not about that one, so a file that exists
// under the completed name is not replaced: the first free "wall (2).laz", "wall (3).laz" ... is taken. A name typed
// with its ending is returned as it is: the dialog asked. waiting: the files of exports not finished when the dialog
// opened. One that is not on the disk when the dialog has closed is one it could not ask about: it counts as existing,
// also for a name typed with its ending. One that is there was asked about, and the answer "Replace" holds. (Only an
// export finished in the moment between the click and this call is taken for one asked about.)
std::filesystem::path export_file_for(const std::filesystem::path &typed, const std::vector<std::filesystem::path> &waiting = {});
