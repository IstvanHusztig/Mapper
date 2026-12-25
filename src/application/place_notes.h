#pragma once

// The places to check as the user's notes (per-term-probes 10.3b, the user 2026-12-16): the result view's list, each
// place's text editable, places deleted and added at a node, saved with the result (places_to_check.json, written and
// read by the infrastructure's place_notes_file). Once the user has changed the list, the saved list is the list; until
// then it is the found places (result_places.h).

struct ResultPlaces; // result_places.h

#include <Eigen/Core>

#include <array>
#include <optional>
#include <string>
#include <vector>

// a colour the user picked for a pass of a spot (10.5b), known by a time within the pass: its number changes with the
// radius it is looked for in
struct PassColour
{
    double time_s = 0.0;        // on the recording's clock
    std::array<int, 3> rgb = {}; // 0 to 255
    bool operator==(const PassColour &) const = default;
};

// what the user looks into at a spot (10.4, D35; 10.5, D39): the walk's passes near it, from and to on the recording's
// clock, how far around it the passes that measured it are looked for, and the colours picked for them. A merging spot
// (merge-two-clouds) has none of it: the base of both is the place's name and position (the user, 2026-12-25).
struct SpotAnalysis
{
    std::vector<std::array<double, 2>> passes;
    float radius_m = 0.5f;
    std::vector<PassColour> pass_colours;
    bool operator==(const SpotAnalysis &) const = default;
};

struct PlaceNote
{
    std::string id;                        // found: the report's P<first>-<last>; added: A<n>
    std::string title;                     // its name in the list: a found place starts with place_words, an added one with its time
    std::string text;                      // the user's note below it; empty at first
    int first_window = 0, last_window = 0; // the record's window numbers (1-based), inclusive
    std::optional<double> time_s;          // an added place: its node's time, on the recording's clock; a section: its first node's
    std::optional<double> end_time_s;      // a section the user marked (10.4): its last node's time; empty: one node
    std::string symptom;                   // what the user saw there (place_symptoms); empty: not said
    bool added = false;                    // added by the user, not found
    std::optional<std::array<double, 3>> spot; // a spot of the cloud the user marked (10.4, design D35): its position in the result's map
    std::optional<SpotAnalysis> analysis;      // a spot to look into; a spot without it: one to merge this result with another one
    bool merging() const { return spot && !analysis; }
};

struct PlaceNotes
{
    std::vector<PlaceNote> places; // in the list's order
};

// what the user can say they saw at a place (10.4): pose error, doubled wall, bent passage, blurred or missing surface,
// other
const std::vector<std::string> &place_symptoms();

// the passes of a walk near a spot (design D35): the nodes within near_m of it, in their order, form runs; runs whose
// gap in time (the last node of one to the first of the next) is under join_s are one pass; each pass is from its first
// node's time to its last's. positions and times: one per node, times on any clock (the passes are on it)
std::vector<std::array<double, 2>> passes_near(const std::vector<Eigen::Vector3f> &positions, const std::vector<double> &times, const Eigen::Vector3f &spot,
                                               double near_m, double join_s);

// the found places as notes, their text the plain words
PlaceNotes place_notes_from_found(const ResultPlaces &found);

// the found places the list no longer has (deleted), appended at its end in the found order; how many
int restore_found(PlaceNotes &notes, const ResultPlaces &found);

// how many found places the list does not have
int missing_found(const PlaceNotes &notes, const ResultPlaces &found);

// the id of a place the user adds: A<n>, one more than the largest A<n> in the list
std::string next_added_id(const PlaceNotes &notes);
