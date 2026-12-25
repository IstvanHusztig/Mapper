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

    bool warns(const std::vector<CardLine> &lines)
    {
        return std::any_of(lines.begin(), lines.end(), [](const CardLine &line) { return line.warning; });
    }

    // passes moved by the later stages this far along y
    PlaceCard passes(const std::vector<double> &moved)
    {
        PlaceCard card;
        for (const double y : moved)
        {
            CardPart part;
            part.moved = Eigen::Vector3d(0.0, y, 0.0);
            part.largest_m = y;
            card.parts.push_back(part);
        }
        return card;
    }
}

TEST_CASE("card words: a spot's passes, which of them has a problem and which was moved against the first")
{
    PlaceCard card = passes({0.1, 0.6});
    std::vector<CardLine> lines = card_lines(card, {"Pass 1", "Pass 2"});
    REQUIRE(lines.size() == 1);
    CHECK(lines[0].text == "After the odometry, pass 2 was moved 0.50 m against pass 1.");
    CHECK_FALSE(warns(lines));

    card.parts[1].bent = 1;
    card.parts[1].not_held = 2;
    lines = card_lines(card, {"Pass 1", "Pass 2"});
    REQUIRE(lines.size() == 2);
    CHECK(lines[0].warning);
    CHECK(lines[0].text == "Pass 2: the path is bent more than the gyro measured and the scans gave no firm hold, so the position along the walk is less sure.");
    CHECK(warns(lines));

    lines = card_lines(passes({0.0, 0.5, 0.004, 0.2}), {"Pass 1", "Pass 2", "Pass 3", "Pass 4"});
    REQUIRE(lines.size() == 1);
    CHECK(lines[0].text == "After the odometry, pass 2 was moved 0.50 m and pass 4 0.20 m against pass 1.");
    CHECK(says(card_lines(passes({0.3, 0.3}), {"Pass 1", "Pass 2"}), "were not moved against each other"));
}

TEST_CASE("card words: one part; what is not measured is not said to be unmoved; nothing to say is no line")
{
    CHECK(says(card_lines(passes({0.3}), {}), "this part of the walk was moved by up to 0.30 m"));
    CHECK(says(card_lines(passes({0.001}), {}), "was not moved"));
    PlaceCard card = passes({0.3});
    card.parts[0].fast = card.parts[0].bias_high = 1;
    CHECK(says(card_lines(card, {}), "Here: the path moves faster than a person walks and the gyro's error"));

    card = passes({0.1, 0.6});
    card.parts[1].moved.reset();
    CHECK(card_lines(card, {"Pass 1", "Pass 2"}).empty());
    CHECK(card_lines(PlaceCard(), {}).empty());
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
            spot.analysis.emplace().passes = {{1001.0, 1002.5}, {1006.0, 1007.5}, {1008.0, 1009.0}};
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
    CHECK(card_ask(*shown.result, section, SpotSeen()).windows == std::vector<std::array<int, 2>>{{2, 5}});
    CHECK(card_ask(*shown.result, spot, SpotSeen()).windows.empty()); // its points are not loaded: which passes is not known
    SpotSeen seen = seen_twice();
    CardAsk ask = card_ask(*shown.result, spot, seen);
    CHECK(ask.windows == std::vector<std::array<int, 2>>{{2, 2}, {7, 7}});
    CHECK(ask.names == std::vector<std::string>{"Pass 1", "Pass 2"});
    seen.passes.seen.insert(seen.passes.seen.begin(), SpotPass{900.0, 901.0, 9}); // no window there: the others keep their numbers
    CHECK(card_ask(*shown.result, spot, seen).names == std::vector<std::string>{"Pass 2", "Pass 3"});
}

TEST_CASE("card book: a card is kept until its windows or the result are others")
{
    Shown shown;
    const ScenePlace &spot = shown.session.places[1];
    CardBook book;
    const auto flag = [&](Check flag) {
        for (SavedWindow &w : shown.result->windows)
        {
            w.verdict = WindowVerdict();
            w.verdict->fast = flag;
        }
    };
    flag(Check::clear);
    REQUIRE_FALSE(warns(book.of(shown.session, *shown.result, spot, seen_twice())));
    flag(Check::trigger); // not seen as long as the card is kept
    CHECK_FALSE(warns(book.of(shown.session, *shown.result, spot, seen_twice())));
    SpotSeen seen = seen_twice();
    seen.passes.seen.pop_back();
    CHECK(warns(book.of(shown.session, *shown.result, spot, seen)));
    flag(Check::clear);
    CHECK(warns(book.of(shown.session, *shown.result, spot, seen)));
    shown.session.result_number = 8;
    CHECK_FALSE(warns(book.of(shown.session, *shown.result, spot, seen)));
}

TEST_CASE("card of the marks: none while the list is another result's, or for a place that is gone")
{
    const Shown shown;
    for (SavedWindow &w : shown.result->windows)
    {
        w.verdict = WindowVerdict();
        w.verdict->fast = Check::trigger;
    }
    PlaceMarks marks;
    CHECK(warns(marks.card(shown.session, shown.result, 7, 0)));
    CHECK(marks.card(shown.session, shown.result, 8, 0).empty());
    CHECK(marks.card(shown.session, nullptr, 7, 0).empty());
    CHECK(marks.card(shown.session, shown.result, 7, 9).empty());
}
