// The places to check as the user's notes (per-term-probes 10.3b): the found places as notes, bringing deleted ones
// back, the ids of added places, the file in the result folder (UTF-8, a folder named with an umlaut, a file that can't
// be used left as it is), and the session's list (located, added at a node, saved and read back).

#include <doctest/doctest.h>

#include "place_notes.h"
#include "place_notes_file.h"
#include "result_places.h"
#include "gui_view_model.h"
#include "place_marks.h"
#include "session_places.h"

#include <filesystem>
#include <fstream>
#include <iterator>
#include <array>
#include <optional>
#include <string>
#include <vector>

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

    // a list with one marked place, its spot's keys as given
    void write_spot(const fs::path &folder, const std::string &keys)
    {
        std::ofstream out(folder / "places_to_check.json", std::ios::binary | std::ios::trunc);
        out << R"({"schema": 1, "places": [{"id": "A1", "title": "t", "text": "", "first_window": 1, "last_window": 1, "added": true, "time_s": 5.0, )"
            << keys << "}]}";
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
    CHECK(weak.centre == session.nodes()[3].position); // its middle node
    CHECK(weak.radius_m == doctest::Approx(2.0));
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

TEST_CASE("place notes: the middle of a part of the walk lies on the walk, also where it bends")
{
    // out along x and back along y: the mean of the nodes lies beside both
    Session session;
    session.start_s = 100.0;
    session.windows.assign(1, SessionWindow());
    for (int n = 0; n <= 10; n++)
        session.add_node({n <= 5 ? Eigen::Vector3f(static_cast<float>(n), 0.0f, 0.0f) : Eigen::Vector3f(5.0f, static_cast<float>(n - 5), 0.0f), 0, static_cast<float>(n)});
    const std::vector<TrajectoryNode> &nodes = session.nodes();
    Eigen::Vector3f centre;
    float radius_m = 0.0f;
    REQUIRE(locate_range(session, 100.0, 110.0, centre, radius_m));
    CHECK(centre == nodes[5].position);
    CHECK(radius_m == doctest::Approx(5.0));
    REQUIRE(add_section(session, 0, 10, "all of it"));
    CHECK(session.places[0].centre == nodes[5].position);
    CHECK_FALSE(locate_range(session, 200.0, 210.0, centre, radius_m));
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
    CHECK(section.centre == session.nodes()[6].position); // its middle node, not the mean of them (the user, 2026-12-23)
    CHECK(section.radius_m == doctest::Approx(3.0));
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
    CHECK(marks.apply(start, session, std::nullopt, model.result()) == true); // a frame, but nothing started without a node
    CHECK_FALSE(marks.section_from());
    CHECK(marks.apply(start, session, 4, model.result()));
    CHECK(marks.section_from() == std::optional<std::size_t>(4));
    CHECK(marks.view(session, true).section_from_s == session.nodes()[4].time_s);
    PlaceRequest end;
    end.end_section = true;
    CHECK(marks.apply(end, session, 9, model.result()));
    REQUIRE(session.places.size() == 1);
    CHECK(session.places[0].end_time_s);
    CHECK(session.places[0].first_node == 4);
    CHECK(session.places[0].last_node == 9);
    CHECK(marks.selected() == std::optional<std::size_t>(0));
    CHECK_FALSE(marks.section_from());
    CHECK_FALSE(marks.view(session, true).save_error.empty());

    PlaceRequest add;
    add.add_place = true;
    CHECK_FALSE(marks.apply(add, session, std::nullopt, model.result())); // no picked node: nothing
    CHECK(marks.apply(add, session, 1, model.result()));
    REQUIRE(session.places.size() == 2);
    CHECK(session.places[1].title.rfind("Place at ", 0) == 0);
    CHECK(marks.selected() == std::optional<std::size_t>(1));
    PlaceRequest remove;
    remove.delete_place = 0;
    CHECK(marks.apply(remove, session, std::nullopt, model.result()));
    CHECK(session.places.size() == 1);
    CHECK(marks.selected() == std::optional<std::size_t>(0)); // the same place, one up

    CHECK(marks.apply(start, session, 2, model.result()));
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
    PlaceMarks::ask_full_density(session, model.result());
    CHECK(session.places[0].full_density == std::vector<std::uint64_t>{0}); // one range, no number
    session.places[0].full_density = {42}; // a number the view-model no longer holds
    marks.go_to(0, session, model.result());
    CHECK(marks.selected() == std::optional<std::size_t>(0));
    CHECK(session.places[0].full_density == std::vector<std::uint64_t>{0}); // asked again by ask_full_density
}

TEST_CASE("place notes: a walk's passes near a spot, runs joined across a short gap, apart across a long one")
{
    std::vector<Eigen::Vector3f> positions;
    std::vector<double> times;
    // out along x and back: near the origin at the start and at the end
    for (int k = 0; k < 10; k++)
        positions.emplace_back(static_cast<float>(k), 0.0f, 0.0f);
    for (int k = 9; k >= 0; k--)
        positions.emplace_back(static_cast<float>(k), 0.0f, 0.0f);
    for (int k = 0; k < 20; k++)
        times.push_back(1000.0 + k);
    std::vector<std::array<double, 2>> passes = passes_near(positions, times, Eigen::Vector3f::Zero(), 2.5, 2.0);
    REQUIRE(passes.size() == 2);
    CHECK(passes[0] == std::array<double, 2>{1000.0, 1002.0});
    CHECK(passes[1] == std::array<double, 2>{1017.0, 1019.0});
    CHECK(passes_near(positions, times, Eigen::Vector3f(50.0f, 0.0f, 0.0f), 2.5, 2.0).empty());

    // a node out of reach for 1 s joins the runs around it (gap under 2 s); for 2 s it does not
    const std::vector<Eigen::Vector3f> blink{Eigen::Vector3f::Zero(), Eigen::Vector3f(9.0f, 0.0f, 0.0f), Eigen::Vector3f::Zero()};
    CHECK(passes_near(blink, {0.0, 0.5, 1.0}, Eigen::Vector3f::Zero(), 2.5, 2.0).size() == 1);
    CHECK(passes_near(blink, {0.0, 1.0, 2.0}, Eigen::Vector3f::Zero(), 2.5, 2.0).size() == 2);
}

TEST_CASE("place notes: a spot gets the window that measured it and its passes; the measuring window is a pass even from farther")
{
    Session session = ten_windows(100.0); // nodes at x = 0..19 m, a node a second, two nodes a window
    REQUIRE(node_at_time(session, 103.4) == std::optional<std::size_t>(3));
    REQUIRE(node_at_time(session, 50.0) == std::optional<std::size_t>(0));
    REQUIRE(node_at_time(session, 500.0) == std::optional<std::size_t>(19));

    // 5 m beside the walk at x = 3.4, measured at 103.4 s: within 6 m are the nodes at x = 1..6
    REQUIRE(add_spot_at(session, Eigen::Vector3f(3.4f, 5.0f, 0.0f), 103.4, "a spot", 6.0));
    ScenePlace &spot = session.places.back();
    CHECK(spot.spot);
    CHECK(spot.located);
    CHECK(spot.first_window == 1); // node 3's window: the one that measured it
    CHECK(spot.last_window == 1);
    CHECK(spot.first_number == 2);
    CHECK(spot.centre.isApprox(Eigen::Vector3f(3.4f, 5.0f, 0.0f)));
    REQUIRE(spot.analysis);
    REQUIRE(spot.analysis->passes.size() == 1);
    CHECK(spot.analysis->passes[0] == std::array<double, 2>{101.0, 106.0});
    CHECK(section_ranges(spot) == spot.analysis->passes); // each pass loaded at full density

    // within 4 m nothing of the walk: the measuring window's own time is its pass
    REQUIRE(add_spot_at(session, Eigen::Vector3f(3.4f, 5.0f, 0.0f), 103.4, "a far spot", 4.0));
    REQUIRE(session.places.back().analysis->passes.size() == 1);
    CHECK(session.places.back().analysis->passes[0] == std::array<double, 2>{102.0, 103.0}); // window 1: nodes 2 and 3

    // saved and located again as it was (the first spot: the list has grown since)
    const ScenePlace &first = session.places[0];
    const PlaceNotes notes = place_notes_of(session);
    REQUIRE(notes.places[0].spot);
    CHECK((*notes.places[0].spot)[0] == doctest::Approx(3.4));
    CHECK(notes.places[0].analysis == first.analysis);
    const std::vector<ScenePlace> again = scene_places(session, notes);
    REQUIRE(again.size() == 2);
    CHECK(again[0].spot);
    CHECK(again[0].first_window == 1);
    CHECK(again[0].analysis == first.analysis);
    CHECK(again[0].centre.isApprox(first.centre));
}

TEST_CASE("place notes: a spot's radius is saved with it; a list from before it had one reads as half a metre")
{
    const Folder folder;
    Session session = ten_windows(100.0);
    REQUIRE(add_spot_at(session, Eigen::Vector3f(3.4f, 5.0f, 0.0f), 103.4, "a spot", 6.0));
    session.places[0].analysis->radius_m = 0.75f;
    session.places[0].analysis->pass_colours = {{1234.5, {10, 20, 255}}};
    REQUIRE(write_place_notes(folder.path, place_notes_of(session)).empty());
    PlaceNotesRead read = read_place_notes(folder.path);
    REQUIRE(read.notes);
    CHECK(scene_places(session, *read.notes)[0].analysis->radius_m == 0.75f);
    CHECK(scene_places(session, *read.notes)[0].analysis->pass_colours == session.places[0].analysis->pass_colours);

    write_spot(folder.path, R"("spot": [3.4, 5, 0])");
    read = read_place_notes(folder.path);
    REQUIRE(read.notes);
    REQUIRE(read.notes->places[0].analysis);
    CHECK(scene_places(session, *read.notes)[0].analysis->radius_m == 0.5f);
}

TEST_CASE("place notes: a merging spot has only its name and position, loads nothing and is saved so; one saved with passes reads the same")
{
    const Folder folder;
    Session session = ten_windows(100.0);
    REQUIRE(add_merging_spot_at(session, Eigen::Vector3f(3.4f, 5.0f, 0.0f), 103.4, "Merging spot 1"));
    const ScenePlace &spot = session.places[0];
    CHECK(spot.merging());
    CHECK(spot.located);
    CHECK(spot.first_window == 1);
    CHECK(section_ranges(spot).empty());
    CHECK_FALSE(export_of(session, 0, 1.5f, folder.path));

    REQUIRE(write_place_notes(folder.path, place_notes_of(session)).empty());
    const std::string saved = file_text(folder.path / "places_to_check.json");
    CHECK(saved.find("\"merging\"") != std::string::npos);
    CHECK(saved.find("passes") == std::string::npos);
    CHECK(saved.find("radius") == std::string::npos);
    const PlaceNotesRead read = read_place_notes(folder.path);
    REQUIRE(read.notes);
    CHECK(read.notes->places[0].merging());
    CHECK(read.notes->places[0].title == "Merging spot 1");

    write_spot(folder.path, R"("spot": [3.4, 5, 0], "merging": true, "passes": [[101, 106]], "spot_radius_m": 0.5)"); // as saved before 2026-12-25
    const PlaceNotesRead earlier = read_place_notes(folder.path);
    REQUIRE(earlier.notes);
    CHECK(earlier.notes->places[0].merging());
}

TEST_CASE("place marks: a section and a spot say when the result was not judged, and nothing else says it")
{
    Session session = ten_windows(100.0);
    REQUIRE(add_section(session, 0, 3, "a section"));
    REQUIRE(add_spot_at(session, Eigen::Vector3f(9.0f, 1.0f, 0.0f), 109.0, "a spot", 3.0));
    REQUIRE(add_place_at(session, 2, "a place"));
    for (const ScenePlace &p : session.places)
        CHECK(not_judged(session, p).empty()); // judged, nothing found: the list shows it

    session.places_note = "the result has no window record";
    CHECK(not_judged(session, session.places[0]) == "Not judged: the result has no window record");
    CHECK(not_judged(session, session.places[1]) == "Not judged: the result has no window record");
    CHECK(not_judged(session, session.places[2]).empty()); // a node place is no mark

    ScenePlace found;
    found.id = "P5-6";
    session.found_places.push_back(found);
    CHECK(not_judged(session, session.places[0]).empty());
}

TEST_CASE("place marks: undo and redo of the list's changes, typing in one field one step, at most 100 steps, emptied by forget")
{
    GuiViewModel model; // no result shown: the saves are refused, the list changes all the same
    PlaceMarks marks;
    Session session = ten_windows(100.0);
    session.result_number = 7;
    const auto undos_left = [&] {
        int n = 0;
        PlaceRequest undo;
        undo.undo = true;
        while (marks.view(session, true).can_undo && marks.apply(undo, session, std::nullopt, model.result()))
            n++;
        return n;
    };
    CHECK_FALSE(marks.view(session, true).can_undo);
    PlaceRequest add;
    add.add_place = true;
    REQUIRE(marks.apply(add, session, 2, model.result()));
    REQUIRE(marks.apply(add, session, 4, model.result()));
    PlaceRequest remove;
    remove.delete_place = 0;
    REQUIRE(marks.apply(remove, session, std::nullopt, model.result()));
    CHECK(marks.view(session, true).deleted == "Place 1 deleted");
    REQUIRE(session.places.size() == 1);

    PlaceRequest undo;
    undo.undo = true;
    REQUIRE(marks.apply(undo, session, std::nullopt, model.result()));
    CHECK(session.places.size() == 2);
    CHECK(marks.view(session, true).deleted.empty());
    CHECK(marks.view(session, true).can_redo);
    PlaceRequest redo;
    redo.redo = true;
    REQUIRE(marks.apply(redo, session, std::nullopt, model.result()));
    CHECK(session.places.size() == 1);
    REQUIRE(marks.apply(undo, session, std::nullopt, model.result()));

    // typing in one note is one step; the title then another; a symptom one more
    PlaceRequest typed;
    typed.places_changed = true;
    typed.edited_field = session.places[0].id + ":note";
    for (const char *text : {"a", "ab", "abc"})
    {
        session.places[0].words = text;
        REQUIRE(marks.apply(typed, session, std::nullopt, model.result()));
    }
    typed.edited_field = session.places[0].id + ":title";
    session.places[0].title = "renamed";
    REQUIRE(marks.apply(typed, session, std::nullopt, model.result()));
    PlaceRequest symptom;
    symptom.places_changed = true;
    session.places[0].symptom = "doubled wall";
    REQUIRE(marks.apply(symptom, session, std::nullopt, model.result()));
    REQUIRE(marks.apply(undo, session, std::nullopt, model.result()));
    CHECK(session.places[0].symptom.empty());
    CHECK(session.places[0].title == "renamed");
    REQUIRE(marks.apply(undo, session, std::nullopt, model.result()));
    CHECK(session.places[0].title != "renamed");
    CHECK(session.places[0].words == "abc");
    REQUIRE(marks.apply(undo, session, std::nullopt, model.result()));
    CHECK(session.places[0].words.empty()); // the three keystrokes at once
    CHECK(undos_left() == 2);                // the two adds
    CHECK(session.places.empty());

    // a change after an undo ends the redo
    REQUIRE(marks.apply(add, session, 2, model.result()));
    CHECK_FALSE(marks.view(session, true).can_redo);

    // at most 100 steps
    for (int k = 0; k < 110; k++)
        REQUIRE(marks.apply(add, session, 3, model.result()));
    CHECK(undos_left() == static_cast<int>(PlaceMarks::undo_steps));

    // another result: no steps
    REQUIRE(marks.apply(add, session, 3, model.result()));
    marks.forget();
    CHECK_FALSE(marks.view(session, true).can_undo);
    session.result_number = 8; // the view of another result starts again too
    CHECK_FALSE(marks.view(session, true).can_undo);
    REQUIRE(marks.apply(add, session, 3, model.result()));
    CHECK(marks.view(session, true).can_undo);
    session.result_number = 9;
    CHECK_FALSE(marks.view(session, true).can_undo);
}

TEST_CASE("place marks: an undo keeps a place's loaded ranges while it is there, and one brought back asks again")
{
    GuiViewModel model;
    PlaceMarks marks;
    Session session = ten_windows(100.0);
    session.result_number = 3;
    CHECK_FALSE(marks.view(session, true).can_undo);
    PlaceRequest start, end;
    start.start_section = true;
    end.end_section = true;
    REQUIRE(marks.apply(start, session, 2, model.result()));
    REQUIRE(marks.apply(end, session, 6, model.result()));
    session.places[0].full_density = {11}; // as loaded
    PlaceRequest add;
    add.add_place = true;
    REQUIRE(marks.apply(add, session, 8, model.result()));
    PlaceRequest undo;
    undo.undo = true;
    REQUIRE(marks.apply(undo, session, std::nullopt, model.result())); // the place goes, the section stays
    REQUIRE(session.places.size() == 1);
    CHECK(session.places[0].full_density == std::vector<std::uint64_t>{11});
    REQUIRE(marks.apply(undo, session, std::nullopt, model.result())); // the section goes (its range dropped)
    CHECK(session.places.empty());
    PlaceRequest redo;
    redo.redo = true;
    REQUIRE(marks.apply(redo, session, std::nullopt, model.result())); // back, without a number: asked again
    REQUIRE(session.places.size() == 1);
    CHECK(session.places[0].full_density.empty());
}

TEST_CASE("place notes: a spot's position and passes saved and read back exactly; a malformed one left out, the place kept")
{
    const Folder folder;
    PlaceNotes notes;
    PlaceNote spot;
    spot.id = "A1";
    spot.title = "Spot at 1:02";
    spot.first_window = spot.last_window = 7;
    spot.added = true;
    spot.time_s = 1234.5678901234;
    spot.spot = std::array<double, 3>{12.345678, -3.25, 0.125};
    spot.analysis.emplace().passes = {{1230.25, 1240.5}, {1500.0, 1512.75}};
    notes.places.push_back(spot);
    REQUIRE(write_place_notes(folder.path, notes).empty());
    const PlaceNotesRead read = read_place_notes(folder.path);
    REQUIRE(read.notes);
    REQUIRE(read.notes->places.size() == 1);
    const PlaceNote &back = read.notes->places[0];
    CHECK(back.spot == spot.spot);
    CHECK(back.analysis == spot.analysis);
    CHECK(back.time_s == spot.time_s);
    CHECK_FALSE(back.end_time_s); // not a section

    // written by hand or by a newer build: a pass that is not two numbers, then a spot that is not three
    write_spot(folder.path, R"("spot": [1, 2, 3], "passes": [[1, 2], [3], "x"])");
    PlaceNotesRead odd = read_place_notes(folder.path);
    REQUIRE(odd.notes);
    REQUIRE(odd.notes->places.size() == 1);
    REQUIRE(odd.notes->places[0].analysis);
    CHECK(odd.notes->places[0].analysis->passes == std::vector<std::array<double, 2>>{{1.0, 2.0}});
    write_spot(folder.path, R"("spot": [1, 2], "passes": [[1, 2]])");
    odd = read_place_notes(folder.path);
    REQUIRE(odd.notes);
    REQUIRE(odd.notes->places.size() == 1);
    CHECK_FALSE(odd.notes->places[0].spot);
    CHECK_FALSE(odd.notes->places[0].analysis);
}

TEST_CASE("place marks: the map's menu without a node starts the crosshair; the spot it places is one undo step")
{
    PlaceMarks marks;
    GuiViewModel model; // no result shown: the saves fail, the list changes
    Session session = ten_windows(100.0);
    marks.open_cloud_menu();
    const MarksMenu cloud = marks.menu(session);
    CHECK(cloud.on_cloud);
    CHECK_FALSE(cloud.start);
    marks.open_menu(3);
    const MarksMenu node = marks.menu(session);
    CHECK_FALSE(node.on_cloud);
    CHECK(node.start);

    marks.set_spot_near_m(6.0);
    PlaceRequest spot;
    spot.add_spot = SpotAt{Eigen::Vector3f(3.4f, 5.0f, 0.0f), 103.4};
    CHECK(marks.apply(spot, session, std::nullopt, model.result()));
    REQUIRE(session.places.size() == 1);
    CHECK(session.places[0].spot);
    CHECK(session.places[0].first_window == 1);
    CHECK(marks.selected() == std::optional<std::size_t>(0));
    PlaceRequest undo;
    undo.undo = true;
    CHECK(marks.apply(undo, session, std::nullopt, model.result()));
    CHECK(session.places.empty());
}

TEST_CASE("place notes: the notes a result cannot show are saved again, not lost")
{
    // the list was made when the result still had its windows 40 and 41 (a record gone or shorter, R99)
    PlaceNotes saved;
    PlaceNote here, gone;
    here.id = "P2-3";
    here.first_window = 2;
    here.last_window = 3;
    gone.id = "P40-41";
    gone.first_window = 40;
    gone.last_window = 41;
    gone.title = "the doubled wall";
    gone.text = "seen from both sides";
    saved.places = {gone, here};

    Session session = ten_windows(100.0);
    session.places = scene_places(session, saved, &session.places_not_here);
    REQUIRE(session.places.size() == 1);
    CHECK(session.places[0].id == "P2-3");
    REQUIRE(session.places_not_here.places.size() == 1);

    // the user adds a place: the list saved holds all three
    CHECK(add_place_at(session, 13, "Place at 0:13"));
    const PlaceNotes again = place_notes_of(session);
    REQUIRE(again.places.size() == 3);
    CHECK(again.places[2].id == "P40-41");
    CHECK(again.places[2].first_window == 40);
    CHECK(again.places[2].last_window == 41);
    CHECK(again.places[2].title == "the doubled wall");
    CHECK(again.places[2].text == "seen from both sides");

    // the one shown deleted by the user is gone, the one not shown is not
    session.places.clear();
    REQUIRE(place_notes_of(session).places.size() == 1);
    CHECK(place_notes_of(session).places[0].id == "P40-41");
}
