#include "place_notes.h"
#include "result_places.h"

#include <algorithm>
#include <cctype>

namespace
{
    PlaceNote note_of(const ResultPlace &found)
    {
        PlaceNote note;
        note.id = found.place.id;
        note.title = found.words;
        note.first_window = found.place.first_window;
        note.last_window = found.place.last_window;
        return note;
    }

    bool has(const PlaceNotes &notes, const std::string &id)
    {
        return std::any_of(notes.places.begin(), notes.places.end(), [&](const PlaceNote &n) { return n.id == id; });
    }
}

PlaceNotes place_notes_from_found(const ResultPlaces &found)
{
    PlaceNotes notes;
    for (const ResultPlace &place : found.places)
        notes.places.push_back(note_of(place));
    return notes;
}

int restore_found(PlaceNotes &notes, const ResultPlaces &found)
{
    int restored = 0;
    for (const ResultPlace &place : found.places)
        if (!has(notes, place.place.id))
        {
            notes.places.push_back(note_of(place));
            restored++;
        }
    return restored;
}

int missing_found(const PlaceNotes &notes, const ResultPlaces &found)
{
    return static_cast<int>(std::count_if(found.places.begin(), found.places.end(), [&](const ResultPlace &p) { return !has(notes, p.place.id); }));
}

std::string next_added_id(const PlaceNotes &notes)
{
    int largest = 0;
    for (const PlaceNote &note : notes.places)
    {
        if (note.id.size() < 2 || note.id[0] != 'A' ||
            !std::all_of(note.id.begin() + 1, note.id.end(), [](char c) { return std::isdigit(static_cast<unsigned char>(c)) != 0; }))
            continue;
        if (note.id.size() > 9) // larger than an int holds: not one of ours
            continue;
        largest = std::max(largest, std::stoi(note.id.substr(1)));
    }
    return "A" + std::to_string(largest + 1);
}

const std::vector<std::string> &place_symptoms()
{
    static const std::vector<std::string> symptoms = {"pose error", "doubled wall", "bent passage", "blurred or missing surface", "other"};
    return symptoms;
}

std::vector<std::array<double, 2>> passes_near(const std::vector<Eigen::Vector3f> &positions, const std::vector<double> &times, const Eigen::Vector3f &spot,
                                               double near_m, double join_s)
{
    std::vector<std::array<double, 2>> passes;
    const std::size_t n = std::min(positions.size(), times.size());
    bool inside = false; // the node before was near and belongs to passes.back()
    for (std::size_t k = 0; k < n; k++)
    {
        if (static_cast<double>((positions[k] - spot).norm()) > near_m)
        {
            inside = false;
            continue;
        }
        if (!inside && (passes.empty() || times[k] - passes.back()[1] >= join_s))
            passes.push_back({times[k], times[k]});
        inside = true;
        passes.back()[1] = times[k];
    }
    return passes;
}
