#pragma once

// The places to check as the user's notes, in the result folder (per-term-probes 10.3b): places_to_check.json, UTF-8.
// { "schema": 1, "places": [ { "id", "text", "first_window", "last_window", "added", "time_s" (added places) } ] }

#include "place_notes.h"

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>

inline constexpr const char *place_notes_file_name = "places_to_check.json";
inline constexpr const char *places_report_file_name = "places_report.txt";

struct PlaceNotesRead
{
    std::optional<PlaceNotes> notes; // empty: no file, or one that can't be used (then error says why)
    std::string error;               // empty: read, or no file
    std::int64_t stamp = 0;          // the file's fingerprint as read (place_notes_stamp); 0: no file
};

// the folder's saved list; a file that can't be read or has another schema is left as it is
PlaceNotesRead read_place_notes(const std::filesystem::path &folder);

// writes the list into the folder through a temporary file and a rename, so a failure never leaves half a file; empty
// on success, else why it failed
// known_stamp (if given): the file's fingerprint when it was last read or written here; a file changed since (by another
// window or program) is not written over, and after a write it holds the fingerprint of the text written. A change made
// between the check and the rename is not seen: that needs a lock no other program would honour.
std::string write_place_notes(const std::filesystem::path &folder, const PlaceNotes &notes, std::int64_t *known_stamp = nullptr);
// the report of the places (per-term-probes 10.7), its text as it is; dMapper's own file, always written over; with
// only_over_one, not where none is there. Empty on success, else why it failed
std::string write_places_report(const std::filesystem::path &folder, const std::string &text, bool only_over_one = false);
// the report as it is in the folder; empty: none there, or it can't be read
std::string read_places_report(const std::filesystem::path &folder);
// the list file's fingerprint (of its content), a number that only compares; 0: no file; none: it can't be read now
// (another program holds it, or the folder can't be checked)
std::optional<std::int64_t> place_notes_stamp(const std::filesystem::path &folder);
