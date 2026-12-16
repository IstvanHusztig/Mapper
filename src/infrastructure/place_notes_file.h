#pragma once

// The places to check as the user's notes, in the result folder (per-term-probes 10.3b): places_to_check.json, UTF-8.
// { "schema": 1, "places": [ { "id", "text", "first_window", "last_window", "added", "time_s" (added places) } ] }

#include "place_notes.h"

#include <filesystem>
#include <optional>
#include <string>

inline constexpr const char *place_notes_file_name = "places_to_check.json";

struct PlaceNotesRead
{
    std::optional<PlaceNotes> notes; // empty: no file, or one that can't be used (then error says why)
    std::string error;               // empty: read, or no file
};

// the folder's saved list; a file that can't be read or has another schema is left as it is
PlaceNotesRead read_place_notes(const std::filesystem::path &folder);

// writes the list into the folder through a temporary file and a rename, so a failure never leaves half a file; empty
// on success, else why it failed
std::string write_place_notes(const std::filesystem::path &folder, const PlaceNotes &notes);
