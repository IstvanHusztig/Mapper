// per-term-probes 10.6 (design D40): the card of a place in words.

#include <doctest/doctest.h>

#include "card_book.h"
#include "place_marks.h"

#include <algorithm>

namespace
{
    bool says(const std::vector<CardLine> &lines, const std::string &text)
    {
        return std::any_of(lines.begin(), lines.end(), [&](const CardLine &l) { return l.text.find(text) != std::string::npos; });
    }

    PlaceCard two_passes()
    {
        PlaceCard card;
        card.settings_read = true;
        card.later = {CardStage::LoopClosure};
        card.odometry.windows = card.odometry.judged = 6;
        card.odometry.bent_severely = 1;
        card.odometry.converged = 6;
        card.odometry.held = 5;
        card.odometry.not_held = 1;
        card.odometry.largest_bend_deg = CardValue{12.0, 4, 1063.0};
        for (const double y : {0.0, 0.5})
        {
            CardPart part;
            part.moved.mean = Eigen::Vector3d(0.0, y, 0.0);
            part.moved.first_m = CardValue{y, 3, 1062.0};
            part.moved.last_m = CardValue{y, 5, 1064.0};
            part.moved.largest_m = CardValue{y, 4, 1063.0};
            card.parts.push_back(part);
        }
        return card;
    }
}

TEST_CASE("card words: a spot's two passes, one moved against the other by the loop closure")
{
    const std::vector<CardLine> lines = card_lines(two_passes(), {"Pass 1", "Pass 2"}, 1000.0);
    CHECK(says(lines, "The odometry (6 windows)"));
    CHECK(says(lines, "Flags: 1 bent severely"));
    CHECK(says(lines, "5 by the scans, 1 by nothing"));
    CHECK(says(lines, "Highest speed: not measured"));
    CHECK(says(lines, "By the loop closure"));
    CHECK(says(lines, "Pass 2: moved at its start: 0.50 m, at 1:02"));
    CHECK(says(lines, "at its end: 0.50 m, at 1:04"));
    CHECK(says(lines, "at most: 0.50 m, at 1:03"));
    CHECK(says(lines, "against Pass 1: 0.50 m"));
    CHECK(says(lines, "Which loop closures touch this place"));
    CHECK(says(lines, "the per-term table was off"));
    CHECK_FALSE(says(lines, "each of the later stages")); // only one ran: the move is its
    const auto bend = std::find_if(lines.begin(), lines.end(), [](const CardLine &l) { return l.text.find("Largest bend") == 0; });
    REQUIRE(bend != lines.end());
    CHECK(bend->text.find("12.0 deg") != std::string::npos);
    CHECK(bend->time_s == 1063.0);
}

TEST_CASE("card words: what is missing is named: several stages, no stage, no settings, no verdicts, no record")
{
    PlaceCard card = two_passes();
    card.later = {CardStage::LoopClosure, CardStage::Consistency};
    card.odometry.judged = 0;
    std::vector<CardLine> lines = card_lines(card, {}, 1000.0);
    CHECK(says(lines, "loop closure, consistency together"));
    CHECK(says(lines, "each of the later stages"));
    CHECK(says(lines, "not judged"));
    CHECK(says(lines, "Solver: not recorded"));

    card.later.clear();
    card.window_terms = true;
    lines = card_lines(card, {}, 1000.0);
    CHECK(says(lines, "No stage after the odometry"));
    CHECK_FALSE(says(lines, "Not recorded")); // nothing is missing: no empty heading

    card.settings_read = false;
    CHECK(says(card_lines(card, {}, 1000.0), "settings are missing"));
    card.no_record = "the record is partial";
    lines = card_lines(card, {}, 1000.0);
    REQUIRE(lines.size() == 1);
    CHECK(says(lines, "the record is partial"));
    CHECK(says(card_lines(PlaceCard(), {}, 1000.0), "no window here"));
}

namespace
{
    // ten windows of a second, a section over windows 2-5 and a spot the walk was near three times
    struct Shown
    {
        std::shared_ptr<SavedResult> result = std::make_shared<SavedResult>();
        Session session;

        Shown()
        {
            result->settings_read = true;
            for (int k = 0; k < 10; k++)
            {
                SavedWindow w;
                w.window = k + 1;
                w.first_time_s = 1000.0 + k;
                w.last_time_s = 1000.9 + k;
                result->windows.push_back(w);
            }
            session.start_s = 1000.0;
            session.result_number = 7;
            ScenePlace section, spot;
            section.id = "A1";
            section.first_number = 2;
            section.last_number = 5;
            spot.id = "A2";
            spot.spot = Eigen::Vector3f::Zero();
            spot.passes = {{1001.0, 1002.5}, {1006.0, 1007.5}, {1008.0, 1009.0}};
            session.places = {section, spot};
        }
    };

    SpotSeen seen_twice()
    {
        SpotSeen seen;
        seen.complete = true;
        seen.passes.seen = {{1001.2, 1001.6, 9}, {1006.2, 1006.6, 9}};
        return seen;
    }
}

TEST_CASE("card book: a spot's card goes pass by pass, a section's over its windows")
{
    const Shown shown;
    const ScenePlace &section = shown.session.places[0], &spot = shown.session.places[1];
    CardBook book;
    CHECK(says(book.of(shown.session, *shown.result, section, SpotSeen()), "(4 windows)"));
    CHECK(says(book.of(shown.session, *shown.result, spot, SpotSeen()), "Time near it 3")); // its points are not loaded yet
    SpotSeen seen = seen_twice();
    const std::vector<CardLine> lines = book.of(shown.session, *shown.result, spot, seen);
    CHECK(says(lines, "(2 windows)"));
    CHECK(says(lines, "Pass 2"));
    CHECK_FALSE(says(lines, "Pass 3"));
    seen.passes.seen.insert(seen.passes.seen.begin(), SpotPass{900.0, 901.0, 9}); // no window there: the others keep their numbers
    CHECK(says(book.of(shown.session, *shown.result, spot, seen), "Pass 3"));
    CHECK_FALSE(says(book.of(shown.session, *shown.result, spot, seen), "Pass 1:"));
}

TEST_CASE("card book: a spot nothing measured says that, not that the record is empty")
{
    Shown shown;
    const ScenePlace &spot = shown.session.places[1];
    SpotSeen seen;
    seen.complete = true;
    CHECK(says(CardBook().of(shown.session, *shown.result, spot, seen), "No pass measured this spot"));
    seen.no_cloud = {{1006.0, 1007.5}}; // it may have been measured then: not known
    CHECK(says(CardBook().of(shown.session, *shown.result, spot, seen), "no cloud of some of the times"));
    shown.result->windows.clear();
    shown.result->record_note = "the record is partial";
    CHECK(says(CardBook().of(shown.session, *shown.result, spot, seen), "the record is partial"));
}

TEST_CASE("card book: a card is kept until its windows or the result are others")
{
    Shown shown;
    const ScenePlace &spot = shown.session.places[1];
    CardBook book;
    REQUIRE(says(book.of(shown.session, *shown.result, spot, seen_twice()), "(2 windows)"));
    shown.result->settings_read = false; // not seen as long as the card is kept
    CHECK_FALSE(says(book.of(shown.session, *shown.result, spot, seen_twice()), "settings are missing"));
    SpotSeen seen = seen_twice();
    seen.passes.seen.pop_back();
    CHECK(says(book.of(shown.session, *shown.result, spot, seen), "(1 window)"));
    shown.result->settings_read = true;
    shown.session.result_number = 8;
    CHECK_FALSE(says(book.of(shown.session, *shown.result, spot, seen), "settings are missing"));
}

TEST_CASE("card of the marks: none while the list is another result's, or for a place that is gone")
{
    const Shown shown;
    PlaceMarks marks;
    CHECK(says(marks.card(shown.session, shown.result, 7, 0), "(4 windows)"));
    CHECK(marks.card(shown.session, shown.result, 8, 0).empty());
    CHECK(marks.card(shown.session, nullptr, 7, 0).empty());
    CHECK(marks.card(shown.session, shown.result, 7, 9).empty());
}
