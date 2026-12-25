// per-term-probes 10.7: the report of a result's places, its text.

#include <doctest/doctest.h>

#include "place_report.h"

namespace
{
    // ten windows of a second from 1000 s on, the walk 1 m/s; a found place, a section over windows 2-5 and a spot near
    // which the walk was twice
    struct Marked
    {
        SavedResult result;
        Session session;
        std::vector<ReportedPlace> box;

        Marked()
        {
            result.name = "lio_result_3";
            for (int k = 0; k < 10; k++)
            {
                SavedWindow w;
                w.window = k + 1;
                w.first_time_s = 1000.0 + k;
                w.last_time_s = 1000.9 + k;
                result.windows.push_back(w);
            }
            for (int n = 0; n <= 90; n++)
            {
                ResultNode node;
                node.time_s = 1000.0 + n;
                node.pose.translation() = Eigen::Vector3d(n, 0.0, 0.0);
                result.trajectory.push_back(node);
            }
            session.start_s = 1000.0;
            ScenePlace found, section, spot;
            found.id = "P7-8";
            found.title = "The path is bent";
            found.first_number = 7;
            found.last_number = 8;
            session.found_places = {found};
            section.id = "A1";
            section.title = "Section 0:01 to 0:04";
            section.added = true;
            section.first_number = 2;
            section.last_number = 5;
            section.time_s = 1001.0;
            section.end_time_s = 1004.5;
            section.symptom = "doubled wall";
            section.words = "erdő széle\nsecond line";
            spot.id = "A2";
            spot.title = "Spot at 0:01";
            spot.added = true;
            spot.first_number = spot.last_number = 2;
            spot.time_s = 1001.2;
            spot.spot = Eigen::Vector3f(1.5f, -2.0f, 0.25f);
            spot.analysis.emplace().passes = {{1001.0, 1002.5}, {1006.0, 1007.5}};
            session.places = {found, section, spot};
            box.resize(3);
            box[1].said = {{"Here: the path is bent more than the gyro measured.", true}};
        }
        std::string text() const { return places_report(session, result, box); }
    };

    bool has(const std::string &text, const std::string &part) { return text.find(part) != std::string::npos; }
}

TEST_CASE("place report: the head, a found place and a section with what the user saw and what the run recorded")
{
    const std::string text = Marked().text();
    INFO(text);
    CHECK(has(text, "Result: lio_result_3\nWalk: 90 m in 1:30\nPlaces: 3\n"));
    CHECK(has(text, "1000.000 s on the recording's clock"));
    CHECK(has(text, "\n1. The path is bent (found by dMapper, P7-8)\n   Time: 0:06 to 0:07, windows 7 to 8\n"));
    CHECK(has(text, "\n2. Section 0:01 to 0:04 (a section, A1)\n   Seen there: doubled wall\n   Note: erdő széle\n      second line\n"
                    "   Time: 0:01 to 0:04, windows 2 to 5\n   dMapper: Here: the path is bent more than the gyro measured.\n"));
}

TEST_CASE("place report: a spot's passes with their windows; not known before its points are loaded")
{
    Marked marked;
    std::string text = marked.text();
    INFO(text);
    CHECK(has(text, "\n3. Spot at 0:01 (a spot, A2)\n   Nearest point of the walk: 0:01, window 2\n   Position in the map: 1.50 -2.00 0.25 m, radius 0.50 m\n"));
    CHECK(has(text, "not known: the points around it were not loaded. The walk was near it:\n      0:01 to 0:02, windows 2 to 3\n      0:06 to 0:07, windows 7 to 8\n"));
    CHECK_FALSE(has(text, "Measured by"));

    SpotSeen &seen = marked.box[2].seen;
    seen.complete = true;
    seen.radius_m = 0.5f;
    seen.passes.seen = {{1001.2, 1001.6, 9}};
    seen.near_only = {{1006.0, 1007.5}};
    text = marked.text();
    CHECK(has(text, "   Measured by:\n      Pass 1: 0:01 to 0:01, window 2, 9 points\n   Near, but nothing measured there:\n      0:06 to 0:07, windows 7 to 8\n"));
    CHECK_FALSE(has(text, "not known"));
    CHECK_FALSE(has(text, "looked no farther"));

    seen.passes.seen.clear();
    seen.radius_m = 0.3f;
    text = marked.text();
    CHECK(has(text, "No pass measured it."));
    CHECK(has(text, "loaded only within 0.30 m"));
}

TEST_CASE("place report: a merging spot is only its name and position")
{
    Marked marked;
    marked.session.places[2].analysis.reset();
    const std::string text = marked.text();
    INFO(text);
    CHECK(has(text, "\n3. Spot at 0:01 (a merging spot, A2)\n   Nearest point of the walk: 0:01, window 2\n   Position in the map: 1.50 -2.00 0.25 m\n"));
    CHECK_FALSE(has(text, "The walk was near it"));
    CHECK_FALSE(has(text, "Measured by"));
}

TEST_CASE("place report: a spot whose points are not loaded keeps what the report has of it")
{
    Marked marked;
    SpotSeen &seen = marked.box[2].seen;
    seen.complete = true;
    seen.radius_m = 0.5f;
    seen.passes.seen = {{1001.2, 1001.6, 9}};
    marked.box[2].said = {{"Not judged: no record"}, {"The passes were moved 0.10 m against each other."}};
    const std::string known = marked.text();

    seen = SpotSeen(); // unloaded
    marked.box[2].said = {{"Not judged: no record now"}, {"Something said without the points."}};
    marked.session.places[2].words = "typed later\n   Position in the map: of the user's";
    marked.session.places.erase(marked.session.places.begin()); // its number in the list is another
    marked.box.erase(marked.box.begin());
    const auto text = [&](const std::string &before) { return places_report(marked.session, marked.result, marked.box, before); };
    INFO(text(known));
    CHECK(has(text(known), "\n2. Spot at 0:01 (a spot, A2)\n   Note: typed later\n"));
    CHECK(has(text(known), " m, radius 0.50 m\n   Measured by:\n      Pass 1: 0:01 to 0:01, window 2, 9 points\n"
                           "   dMapper: The passes were moved 0.10 m against each other.\n   dMapper: Not judged: no record now\n"));
    CHECK_FALSE(has(text(known), "not known"));
    CHECK_FALSE(has(text(known), "Something said"));
    CHECK(text(text(known)) == text(known)); // and again

    // not of another walk, another place or radius, or a report that did not know either
    CHECK(has(text(""), "not known"));
    CHECK(has(text(text("")), "not known"));
    marked.session.places[1].analysis->radius_m = 0.8f;
    CHECK(has(text(known), "not known"));
    marked.session.places[1].analysis->radius_m = 0.5f;
    CHECK_FALSE(has(text(known), "not known"));
    marked.session.start_s = 1000.5;
    CHECK(has(text(known), "not known"));
}

TEST_CASE("place report: found places alone are no marks of the user's; a new name or a note is")
{
    Marked marked;
    CHECK(has_marks(marked.session));
    marked.session.places.resize(1); // the found one
    CHECK_FALSE(has_marks(marked.session));
    marked.session.places[0].title = "The doubled sign";
    CHECK(has_marks(marked.session));
    marked.session.places[0].title = marked.session.found_places[0].title;
    marked.session.places[0].words = "seen";
    CHECK(has_marks(marked.session));
    marked.session.places.clear();
    CHECK_FALSE(has_marks(marked.session));
}
