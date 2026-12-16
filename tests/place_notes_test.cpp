// The places to check as the user's notes (per-term-probes 10.3b): the found places as notes, bringing deleted ones
// back, the ids of added places, the file in the result folder (UTF-8, a folder named with an umlaut, a file that can't
// be used left as it is), and the session's list (located, added at a node, saved and read back).

#include <doctest/doctest.h>

#include "place_notes.h"
#include "place_notes_file.h"
#include "result_places.h"
#include "gui_view_model.h"
#include "place_marks.h"
#include "run_view.h"

#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>

namespace fs = std::filesystem;

namespace
{
    ResultPlace found_place(const std::string &id, int first, int last, const std::string &words)
    {
        ResultPlace p;
        p.place.id = id;
        p.place.first_window = first;
        p.place.last_window = last;
        p.words = words;
        return p;
    }

    ResultPlaces three_found()
    {
        ResultPlaces found;
        found.places = {found_place("P2-3", 2, 3, "Weak run, 0:02 to 0:04"), found_place("P5-5", 5, 5, "Bent, 0:05"),
                        found_place("P7-8", 7, 8, "Fast, 0:07 to 0:09")};
        return found;
    }

    // a folder named Höhle under the temp folder, from its code point (the test file is read in the code page)
    struct Folder
    {
        fs::path path = fs::temp_directory_path() / L"dmapper_place_notes_Höhle";
        Folder()
        {
            fs::remove_all(path);
            fs::create_directories(path);
        }
        ~Folder()
        {
            std::error_code error;
            fs::remove_all(path, error);
        }
    };

    std::string file_text(const fs::path &file)
    {
        std::ifstream in(file, std::ios::binary);
        return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
    }

    // ten windows of two nodes each, one metre apart along x, a second apart; the record's windows numbered 1-10
    Session ten_windows(double start_s)
    {
        Session session;
        session.windows.assign(10, SessionWindow());
        for (int k = 0; k < 10; k++)
            session.window_numbers.push_back(k + 1);
        session.start_s = start_s;
        for (std::size_t n = 0; n < 20; n++)
            session.add_node({Eigen::Vector3f(static_cast<float>(n), 0.0f, 0.0f), n / 2, static_cast<float>(n)});
        return session;
    }
}

TEST_CASE("place notes: the found places as notes, deleted ones brought back once, the ids of added places")
{
    const ResultPlaces found = three_found();
    PlaceNotes notes = place_notes_from_found(found);
    REQUIRE(notes.places.size() == 3);
    CHECK(notes.places[0].id == "P2-3");
    CHECK(notes.places[0].title == "Weak run, 0:02 to 0:04");
    CHECK(notes.places[0].text.empty()); // the note starts empty
    CHECK(notes.places[0].first_window == 2);
    CHECK(notes.places[0].last_window == 3);
    CHECK_FALSE(notes.places[0].added);
    CHECK(missing_found(notes, found) == 0);

    notes.places.erase(notes.places.begin() + 1); // the user deleted "Bent"
    notes.places[0].text = "Checked: the wall doubles here";
    CHECK(missing_found(notes, found) == 1);
    CHECK(restore_found(notes, found) == 1);
    REQUIRE(notes.places.size() == 3);
    CHECK(notes.places[2].id == "P5-5"); // at the end
    CHECK(notes.places[0].text == "Checked: the wall doubles here"); // an edited note is kept
    CHECK(restore_found(notes, found) == 0); // nothing twice

    CHECK(next_added_id(notes) == "A1");
    PlaceNote added;
    added.id = "A1";
    added.added = true;
    notes.places.push_back(added);
    added.id = "A7";
    notes.places.push_back(added);
    CHECK(next_added_id(notes) == "A8");
}

TEST_CASE("place notes: the file in a folder named with an umlaut reads back exactly, its text in UTF-8")
{
    const Folder folder;
    CHECK_FALSE(read_place_notes(folder.path).notes); // no file: no list and no error
    CHECK(read_place_notes(folder.path).error.empty());

    PlaceNotes notes = place_notes_from_found(three_found());
    notes.places[1].text = "\xC3\xBCres szakasz, a fal k\xC3\xA9tszer l\xC3\xA1tszik"; // üres ... két ... látszik
    PlaceNote added;
    added.id = "A1";
    added.title = "Place at 1:02";
    added.text = "the passage narrows";
    added.first_window = added.last_window = 4;
    added.time_s = 1234.5;
    added.added = true;
    notes.places.push_back(added);
    CHECK(write_place_notes(folder.path, notes).empty());
    CHECK_FALSE(fs::exists(folder.path / (std::string(place_notes_file_name) + ".tmp")));

    const PlaceNotesRead read = read_place_notes(folder.path);
    REQUIRE(read.notes);
    CHECK(read.error.empty());
    REQUIRE(read.notes->places.size() == 4);
    CHECK(read.notes->places[1].text == notes.places[1].text);
    CHECK(read.notes->places[1].title == notes.places[1].title);
    CHECK(read.notes->places[3].title == "Place at 1:02");
    CHECK(read.notes->places[3].id == "A1");
    CHECK(read.notes->places[3].added);
    REQUIRE(read.notes->places[3].time_s);
    CHECK(*read.notes->places[3].time_s == 1234.5);
    CHECK_FALSE(read.notes->places[0].time_s);
    CHECK(file_text(folder.path / place_notes_file_name).find("\xC3\xA9") != std::string::npos); // é as UTF-8

    // written again: the list replaced, not appended
    notes.places.resize(1);
    CHECK(write_place_notes(folder.path, notes).empty());
    REQUIRE(read_place_notes(folder.path).notes);
    CHECK(read_place_notes(folder.path).notes->places.size() == 1);

    // a list saved before the places had titles: its text is the title, the note empty
    {
        std::ofstream out(folder.path / place_notes_file_name, std::ios::binary | std::ios::trunc);
        out << R"({"schema": 1, "places": [{"id": "P2-3", "text": "Weak run, edited", "first_window": 2, "last_window": 3}]})";
    }
    const PlaceNotesRead old = read_place_notes(folder.path);
    REQUIRE(old.notes);
    REQUIRE(old.notes->places.size() == 1);
    CHECK(old.notes->places[0].title == "Weak run, edited");
    CHECK(old.notes->places[0].text.empty());
}

TEST_CASE("place notes: a file that can't be used is named and left as it is")
{
    const Folder folder;
    const fs::path file = folder.path / place_notes_file_name;
    for (const std::string text : {std::string("{ not json"), std::string("{\"schema\": 2, \"places\": []}"), std::string("{\"schema\": 1}")})
    {
        {
            std::ofstream out(file, std::ios::binary | std::ios::trunc);
            out << text;
        }
        const PlaceNotesRead read = read_place_notes(folder.path);
        CHECK_FALSE(read.notes);
        CHECK(read.error.find(place_notes_file_name) != std::string::npos);
        CHECK(file_text(file) == text);
    }
}

TEST_CASE("place notes: the session's list, located on its nodes, added at a node, the found ones brought back, saved")
{
    Session session = ten_windows(100.0);
    session.found_places = scene_places(session, place_notes_from_found(three_found()));
    REQUIRE(session.found_places.size() == 3);
    const ScenePlace &weak = session.found_places[0]; // windows 2-3: nodes 2 to 5
    CHECK(weak.located);
    CHECK(weak.first_window == 1);
    CHECK(weak.last_window == 2);
    CHECK(weak.centre.x() == doctest::Approx(3.5));
    CHECK(weak.radius_m == doctest::Approx(1.5));
    session.places = session.found_places;

    // a place whose windows this result doesn't have is left out
    PlaceNotes other;
    PlaceNote far;
    far.id = "P40-41";
    far.first_window = 40;
    far.last_window = 41;
    other.places.push_back(far);
    CHECK(scene_places(session, other).empty());

    // deleted, added at node 13 (window 7, 13 s after the first node), the found one back
    session.places.erase(session.places.begin() + 1);
    CHECK(missing_found_places(session) == 1);
    CHECK(add_place_at(session, 13, "Place at 0:13"));
    session.places.back().words = "the floor steps";
    CHECK_FALSE(add_place_at(session, 99, "no such node"));
    const ScenePlace &added = session.places.back();
    CHECK(added.id == "A1");
    CHECK(added.added);
    CHECK(added.first_number == 7);
    REQUIRE(added.time_s);
    CHECK(*added.time_s == doctest::Approx(113.0));
    CHECK(added.centre.x() == doctest::Approx(13.0));
    CHECK(restore_found_places(session) == 1);
    CHECK(restore_found_places(session) == 0);
    CHECK(missing_found_places(session) == 0);
    REQUIRE(session.places.size() == 4);
    CHECK(session.places[3].id == "P5-5");

    // saved and shown again: the same list, the added place at its node
    const std::vector<ScenePlace> again = scene_places(session, place_notes_of(session));
    REQUIRE(again.size() == 4);
    for (std::size_t k = 0; k < again.size(); k++)
    {
        CHECK(again[k].id == session.places[k].id);
        CHECK(again[k].words == session.places[k].words);
        CHECK(again[k].title == session.places[k].title);
        CHECK(again[k].centre.isApprox(session.places[k].centre));
    }
    CHECK(again[2].added);
    CHECK(again[2].radius_m == doctest::Approx(added_place_radius_m));
}

TEST_CASE("place notes: a section marked from one node to another gives exactly its nodes and their windows, saved and read back")
{
    Session session = ten_windows(100.0);
    // nodes 4 to 9: windows 2 to 4 (indices), the record's numbers 3 to 5
    CHECK_FALSE(add_section(session, 4, 4, "one node"));
    CHECK_FALSE(add_section(session, 4, 20, "no such node"));
    CHECK(add_section(session, 9, 4, "Section 0:04 to 0:09")); // either order
    REQUIRE(session.places.size() == 1);
    const ScenePlace &section = session.places[0];
    CHECK(section.id == "A1");
    CHECK(section.added);
    CHECK(section.located);
    CHECK(section.first_window == 2);
    CHECK(section.last_window == 4);
    CHECK(section.first_number == 3);
    CHECK(section.last_number == 5);
    REQUIRE(section.time_s);
    REQUIRE(section.end_time_s);
    CHECK(*section.time_s == doctest::Approx(104.0));
    CHECK(*section.end_time_s == doctest::Approx(109.0));
    CHECK(section.centre.x() == doctest::Approx(6.5));
    CHECK(section.radius_m == doctest::Approx(2.5));
    CHECK(section.first_node == 4);
    CHECK(section.last_node == 9);
    // a right click on its nodes finds it, one beside them does not
    CHECK(section_at_node(session, 4) == std::optional<std::size_t>(0));
    CHECK(section_at_node(session, 9) == std::optional<std::size_t>(0));
    CHECK_FALSE(section_at_node(session, 3));
    CHECK_FALSE(section_at_node(session, 10));
    session.places[0].symptom = "doubled wall";

    // through the file: the same section, the symptom kept
    const Folder folder;
    REQUIRE(write_place_notes(folder.path, place_notes_of(session)).empty());
    const PlaceNotesRead read = read_place_notes(folder.path);
    REQUIRE(read.notes);
    REQUIRE(read.notes->places.size() == 1);
    CHECK(read.notes->places[0].symptom == "doubled wall");
    REQUIRE(read.notes->places[0].end_time_s);
    const std::vector<ScenePlace> again = scene_places(session, *read.notes);
    REQUIRE(again.size() == 1);
    CHECK(again[0].first_window == 2);
    CHECK(again[0].last_window == 4);
    CHECK(again[0].centre.isApprox(section.centre));
    CHECK(again[0].radius_m == doctest::Approx(section.radius_m));
    CHECK(again[0].symptom == "doubled wall");

    // the symptoms the box offers
    CHECK(place_symptoms() == std::vector<std::string>{"pose error", "doubled wall", "bent passage", "blurred or missing surface", "other"});
}

TEST_CASE("place marks: the map's menu offers what fits the node: a mark or a start, an end not on the first node, a delete on a section")
{
    Session session = ten_windows(100.0);
    REQUIRE(add_section(session, 4, 9, "a section"));
    const MarksMenu idle = marks_menu(session, std::nullopt, 2);
    CHECK(idle.start);
    CHECK_FALSE(idle.finish);
    CHECK_FALSE(idle.delete_section);
    CHECK(marks_menu(session, std::nullopt, 5).delete_section == std::optional<std::size_t>(0));
    const MarksMenu on_first = marks_menu(session, 3, 3);
    CHECK_FALSE(on_first.start);
    CHECK(on_first.finish);
    CHECK_FALSE(on_first.end_allowed);
    CHECK(marks_menu(session, 3, 12).end_allowed);
}

TEST_CASE("place marks: a section started and ended at picked nodes, a place added, the selection follows a delete, another result forgets")
{
    GuiViewModel model; // no result shown: every save names why it was not saved
    PlaceMarks marks;
    Session session = ten_windows(100.0);
    PlaceRequest start;
    start.start_section = true;
    CHECK(marks.apply(start, session, std::nullopt, model) == true); // a frame, but nothing started without a node
    CHECK_FALSE(marks.section_from());
    CHECK(marks.apply(start, session, 4, model));
    CHECK(marks.section_from() == std::optional<std::size_t>(4));
    CHECK(marks.view(session, true).section_from_s == session.nodes()[4].time_s);
    PlaceRequest end;
    end.end_section = true;
    CHECK(marks.apply(end, session, 9, model));
    REQUIRE(session.places.size() == 1);
    CHECK(session.places[0].end_time_s);
    CHECK(session.places[0].first_node == 4);
    CHECK(session.places[0].last_node == 9);
    CHECK(marks.selected() == std::optional<std::size_t>(0));
    CHECK_FALSE(marks.section_from());
    CHECK_FALSE(marks.view(session, true).save_error.empty());

    PlaceRequest add;
    add.add_place = true;
    CHECK_FALSE(marks.apply(add, session, std::nullopt, model)); // no picked node: nothing
    CHECK(marks.apply(add, session, 1, model));
    REQUIRE(session.places.size() == 2);
    CHECK(session.places[1].title.rfind("Place at ", 0) == 0);
    CHECK(marks.selected() == std::optional<std::size_t>(1));
    PlaceRequest remove;
    remove.delete_place = 0;
    CHECK(marks.apply(remove, session, std::nullopt, model));
    CHECK(session.places.size() == 1);
    CHECK(marks.selected() == std::optional<std::size_t>(0)); // the same place, one up

    CHECK(marks.apply(start, session, 2, model));
    marks.forget();
    CHECK_FALSE(marks.section_from());
    CHECK_FALSE(marks.selected());
    CHECK(marks.view(session, true).save_error.empty());
}

TEST_CASE("place marks: a section gone to whose full density went at the limit is asked again; one never given a number is asked each time")
{
    GuiViewModel model; // no result shown: nothing loads, every section stays without a number
    PlaceMarks marks;
    Session session = ten_windows(100.0);
    REQUIRE(add_section(session, 4, 9, "a section"));
    PlaceMarks::ask_full_density(session, model);
    CHECK(session.places[0].full_density == 0);
    session.places[0].full_density = 42; // a number the view-model no longer holds
    marks.go_to(0, session, model);
    CHECK(marks.selected() == std::optional<std::size_t>(0));
    CHECK(session.places[0].full_density == 0); // asked again by ask_full_density
}
