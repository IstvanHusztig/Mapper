#include "place_notes_file.h"

#include <nlohmann/json.hpp>

#include <fstream>
#include <random>
#include <utility>
#include <sstream>
#include <system_error>

namespace fs = std::filesystem;

namespace
{
    constexpr int schema = 1;

    // a path in words for a message, UTF-8 (string() throws for a letter outside the code page)
    std::string shown(const fs::path &path)
    {
        const std::u8string name = path.u8string();
        return std::string(name.begin(), name.end());
    }
}

PlaceNotesRead read_place_notes(const fs::path &folder)
{
    PlaceNotesRead out;
    const fs::path file = folder / place_notes_file_name;
    std::error_code error;
    if (!fs::exists(file, error))
        return out;
    try
    {
        std::ifstream in(file, std::ios::binary);
        if (!in)
        {
            out.error = shown(file) + " can't be opened";
            return out;
        }
        const nlohmann::json j = nlohmann::json::parse(in);
        if (!j.is_object() || j.value("schema", 0) != schema || !j.contains("places") || !j["places"].is_array())
        {
            out.error = shown(file) + " is not a list of places of schema " + std::to_string(schema);
            return out;
        }
        PlaceNotes notes;
        for (const nlohmann::json &p : j["places"])
        {
            PlaceNote note;
            note.id = p.at("id").get<std::string>();
            note.text = p.at("text").get<std::string>();
            // a list saved before the places had titles (the first test of 10.3b): its text becomes the title
            if (p.contains("title"))
                note.title = p.at("title").get<std::string>();
            else
                note.title = std::exchange(note.text, std::string());
            note.first_window = p.at("first_window").get<int>();
            note.last_window = p.at("last_window").get<int>();
            note.added = p.value("added", false);
            note.symptom = p.value("symptom", std::string());
            if (p.contains("end_time_s") && p["end_time_s"].is_number())
                note.end_time_s = p["end_time_s"].get<double>();
            if (p.contains("time_s") && p["time_s"].is_number())
                note.time_s = p["time_s"].get<double>();
            notes.places.push_back(std::move(note));
        }
        out.notes = std::move(notes);
    }
    catch (const std::exception &e)
    {
        out.error = shown(file) + " can't be read: " + e.what();
    }
    return out;
}

std::string write_place_notes(const fs::path &folder, const PlaceNotes &notes)
{
    nlohmann::json places = nlohmann::json::array();
    for (const PlaceNote &note : notes.places)
    {
        nlohmann::json p = {{"id", note.id}, {"title", note.title}, {"text", note.text}, {"first_window", note.first_window},
                            {"last_window", note.last_window}, {"added", note.added}};
        if (!note.symptom.empty())
            p["symptom"] = note.symptom;
        if (note.end_time_s)
            p["end_time_s"] = *note.end_time_s;
        if (note.time_s)
            p["time_s"] = *note.time_s;
        places.push_back(std::move(p));
    }
    const nlohmann::json j = {{"schema", schema}, {"places", places}};
    const fs::path file = folder / place_notes_file_name;
    // a name of its own per write, so that two windows on one result never write into one temporary file
    std::random_device random;
    const fs::path temporary = folder / (std::string(place_notes_file_name) + "." + std::to_string(random()) + std::to_string(random()) + ".tmp");
    try
    {
        // text that is not UTF-8 (it never should be: ImGui edits UTF-8) is written with the replacement character
        const std::string text = j.dump(2, ' ', false, nlohmann::json::error_handler_t::replace);
        {
            std::ofstream out(temporary, std::ios::binary | std::ios::trunc);
            if (!out)
                return shown(temporary) + " can't be written";
            out << text << '\n';
            out.close();
            if (!out)
                return shown(temporary) + " can't be written";
        }
        std::error_code error;
        fs::rename(temporary, file, error); // replaces the old list
        if (error)
        {
            const std::string why = shown(file) + " can't be replaced: " + error.message();
            fs::remove(temporary, error);
            return why;
        }
    }
    catch (const std::exception &e)
    {
        return shown(file) + " can't be written: " + e.what();
    }
    return {};
}
