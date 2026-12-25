#include "place_notes_file.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <thread>
#include <fstream>
#include <iterator>
#include <functional>
#include <random>
#include <utility>
#include <sstream>
#include <system_error>

namespace fs = std::filesystem;

namespace
{
    constexpr int schema = 1;

    // a path in words for a message, UTF-8
    std::string shown(const fs::path &path)
    {
        const std::u8string name = path.u8string();
        return std::string(name.begin(), name.end());
    }
}

namespace
{
    // the colours picked for a spot's passes (10.5b): [{"time_s": ..., "rgb": [r, g, b]}]; a malformed one is left out
    void read_pass_colours(const nlohmann::json &p, SpotAnalysis &analysis)
    {
        if (!p.contains("pass_colours") || !p["pass_colours"].is_array())
            return;
        const auto is_channel = [](const nlohmann::json &v) { return v.is_number_integer() && v.get<long long>() >= 0 && v.get<long long>() <= 255; };
        for (const nlohmann::json &c : p["pass_colours"])
            if (c.is_object() && c.contains("time_s") && c["time_s"].is_number() && c.contains("rgb") && c["rgb"].is_array() && c["rgb"].size() == 3 &&
                std::all_of(c["rgb"].begin(), c["rgb"].end(), is_channel))
                analysis.pass_colours.push_back({c["time_s"].get<double>(), {c["rgb"][0].get<int>(), c["rgb"][1].get<int>(), c["rgb"][2].get<int>()}});
    }

    // a spot (10.4, design D35): its position and, unless it is a merging spot, what belongs to its analysis; optional keys
    // an older build ignores; a malformed one is left out
    void read_spot(const nlohmann::json &p, PlaceNote &note)
    {
        const auto numbers = [](const nlohmann::json &a, std::size_t n) {
            return a.is_array() && a.size() == n && std::all_of(a.begin(), a.end(), [](const nlohmann::json &v) { return v.is_number(); });
        };
        if (!p.contains("spot") || !numbers(p["spot"], 3))
            return;
        note.spot = std::array<double, 3>{p["spot"][0].get<double>(), p["spot"][1].get<double>(), p["spot"][2].get<double>()};
        if (p.contains("merging") && p["merging"].is_boolean() && p["merging"].get<bool>())
            return;
        SpotAnalysis &analysis = note.analysis.emplace();
        if (p.contains("passes") && p["passes"].is_array())
            for (const nlohmann::json &pass : p["passes"])
                if (numbers(pass, 2))
                    analysis.passes.push_back({pass[0].get<double>(), pass[1].get<double>()});
        if (p.contains("spot_radius_m") && p["spot_radius_m"].is_number() && p["spot_radius_m"].get<double>() > 0.0)
            analysis.radius_m = p["spot_radius_m"].get<float>();
        read_pass_colours(p, analysis);
    }

    void put_analysis(const SpotAnalysis &analysis, nlohmann::json &p)
    {
        if (!analysis.passes.empty())
            p["passes"] = analysis.passes;
        p["spot_radius_m"] = analysis.radius_m;
        for (const PassColour &c : analysis.pass_colours)
            p["pass_colours"].push_back({{"time_s", c.time_s}, {"rgb", c.rgb}});
    }

    // one place as the file keeps it
    nlohmann::json json_of(const PlaceNote &note)
    {
        nlohmann::json p = {{"id", note.id}, {"title", note.title}, {"text", note.text}, {"first_window", note.first_window},
                            {"last_window", note.last_window}, {"added", note.added}};
        if (!note.symptom.empty())
            p["symptom"] = note.symptom;
        if (note.end_time_s)
            p["end_time_s"] = *note.end_time_s;
        if (note.time_s)
            p["time_s"] = *note.time_s;
        if (note.spot)
            p["spot"] = *note.spot;
        if (note.analysis)
            put_analysis(*note.analysis, p);
        if (note.merging())
            p["merging"] = true;
        return p;
    }

    // one place of the file
    PlaceNote note_of(const nlohmann::json &p)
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
        read_spot(p, note);
        return note;
    }

    // the content's fingerprint, not the file's time: two writes within one tick of the file system's clock have the same
    // time; never 0
    std::int64_t text_stamp(const std::string &bytes)
    {
        return static_cast<std::int64_t>(std::hash<std::string>{}(bytes) | 1u);
    }

    // writes the text through a temporary file and a rename, so a failure never leaves half a file; empty on success,
    // else why it failed
    std::string replace_file(const fs::path &file, const std::string &text)
    {
        // a name of its own per write, so that two windows on one result never write into one temporary file
        std::random_device random;
        fs::path temporary = file;
        temporary += "." + std::to_string(random()) + std::to_string(random()) + ".tmp";
        try
        {
            {
                std::ofstream out(temporary, std::ios::binary | std::ios::trunc);
                if (!out)
                    return shown(file) + " can't be written (its temporary file)";
                out << text;
                out.close();
                if (!out)
                {
                    std::error_code ignored;
                    fs::remove(temporary, ignored); // a part of it may be there (master review of aec82b41)
                    return shown(file) + " can't be written (its temporary file)";
                }
            }
            std::error_code error;
            fs::rename(temporary, file, error); // replaces the old one
            if (error)
            {
                const std::string why = shown(file) + " can't be replaced: " + error.message();
                fs::remove(temporary, error);
                return why;
            }
        }
        catch (const std::exception &e)
        {
            std::error_code ignored;
            fs::remove(temporary, ignored);
            return shown(file) + " can't be written: " + e.what();
        }
        return {};
    }
}

PlaceNotesRead read_place_notes(const fs::path &folder)
{
    PlaceNotesRead out;
    const fs::path file = folder / place_notes_file_name;
    std::error_code error;
    const bool exists = fs::exists(file, error);
    if (error) // not "no list": one may be there (master review of aec82b41)
    {
        out.error = shown(file) + " can't be checked: " + error.message();
        return out;
    }
    if (!exists)
        return out;
    try
    {
        // read once: the fingerprint is that of the bytes parsed (master review of 8a6793d2: read apart, a moment's hold
        // gave a fingerprint of 0 for a list that is there, and the first save was refused for good)
        std::ifstream in(file, std::ios::binary);
        for (int attempt = 0; !in && attempt < 10; attempt++) // another program holding it for a moment (master review of 15fc9e81)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            in.clear();
            in.open(file, std::ios::binary);
        }
        if (!in)
        {
            out.error = shown(file) + " can't be opened (another program may hold it; open the result again later)";
            return out;
        }
        const std::string bytes((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        if (in.bad())
        {
            out.error = shown(file) + " can't be read";
            return out;
        }
        out.stamp = text_stamp(bytes);
        const nlohmann::json j = nlohmann::json::parse(bytes);
        if (!j.is_object() || j.value("schema", 0) != schema || !j.contains("places") || !j["places"].is_array())
        {
            out.error = shown(file) + " is not a list of places of schema " + std::to_string(schema);
            return out;
        }
        PlaceNotes notes;
        for (const nlohmann::json &p : j["places"])
            notes.places.push_back(note_of(p));
        out.notes = std::move(notes);
    }
    catch (const std::exception &e)
    {
        out.error = shown(file) + " can't be read: " + e.what();
    }
    return out;
}

std::optional<std::int64_t> place_notes_stamp(const fs::path &folder)
{
    const fs::path file = folder / place_notes_file_name;
    std::error_code error;
    const bool exists = fs::exists(file, error);
    if (error)
        return std::nullopt;
    if (!exists)
        return 0;
    std::ifstream in(file, std::ios::binary);
    if (!in)
        return std::nullopt; // held by another program without read sharing: not a change
    const std::string bytes((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    if (in.bad())
        return std::nullopt;
    return text_stamp(bytes);
}

std::string write_place_notes(const fs::path &folder, const PlaceNotes &notes, std::int64_t *known_stamp)
{
    // two windows on one result: the list one of them changed is not replaced by the other's (master review of aec82b41)
    const std::optional<std::int64_t> now = known_stamp ? place_notes_stamp(folder) : std::optional<std::int64_t>(0);
    if (!now)
        return shown(folder / place_notes_file_name) + " can't be read now (another program may hold it); it is tried again";
    if (known_stamp && *now != *known_stamp)
        return shown(folder / place_notes_file_name) + " was changed by another window or program since it was read here; reopen the result to see it "
                                                       "(changes here are not saved)";
    nlohmann::json places = nlohmann::json::array();
    for (const PlaceNote &note : notes.places)
        places.push_back(json_of(note));
    const nlohmann::json j = {{"schema", schema}, {"places", places}};
    // text that is not UTF-8 (it never should be: ImGui edits UTF-8) is written with the replacement character
    const std::string text = j.dump(2, ' ', false, nlohmann::json::error_handler_t::replace) + '\n';
    if (const std::string why = replace_file(folder / place_notes_file_name, text); !why.empty())
        return why;
    if (known_stamp)
        *known_stamp = text_stamp(text); // the text written, not the file read again: a change made since is not taken as ours
    return {};
}

std::string write_places_report(const fs::path &folder, const std::string &text, bool only_over_one)
{
    std::error_code ignored;
    if (only_over_one && !fs::exists(folder / places_report_file_name, ignored))
        return {};
    return replace_file(folder / places_report_file_name, text);
}

std::string read_places_report(const fs::path &folder)
{
    std::ifstream in(folder / places_report_file_name, std::ios::binary);
    return std::string((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
}
