// per-term-probes 10.6 (design D40): the card of a place, on made-up results.

#include <doctest/doctest.h>

#include "place_card.h"

#include "report_later.h"
#include "run_reporting.h"
#include "run_result_folder.h"
#include "saved_result_folder.h"
#include "synthetic_recording.h"

#include <cstdlib>
#include <filesystem>

namespace
{
    constexpr double start_s = 1000.0;

    // ten windows of one second, a node at each border, walking 1 m/s along x; from window `from` on (1-based) the later
    // stages moved the walk by `moved` (at its last node)
    SavedResult walk(int from, const Eigen::Vector3d &moved)
    {
        SavedResult result;
        result.settings_read = true;
        result.settings.use_loop_closure = true;
        result.settings.use_passage_fit = result.settings.use_consistency = false;
        for (int n = 0; n <= 10; n++)
        {
            ResultNode node;
            node.time_s = start_s + n;
            node.pose.translation() = Eigen::Vector3d(n, 0.0, 0.0) + (n >= from ? moved : Eigen::Vector3d::Zero());
            result.trajectory.push_back(node);
        }
        for (int k = 0; k < 10; k++)
        {
            SavedWindow w;
            w.window = k + 1;
            w.first_time_s = start_s + k + 0.01; // points and nodes between two windows are one's only
            w.last_time_s = start_s + k + 1;
            w.last_position = Eigen::Vector3d(k + 1, 0.0, 0.0);
            WindowReadings readings;
            readings.information_ratio = 0.8;
            readings.duration_s = 0.99; // without one the loop closure's rule does not judge a window
            w.readings = readings;
            WindowVerdict verdict;
            verdict.bent = verdict.bent_severely = verdict.fast = verdict.bias_high = Check::clear;
            verdict.evidence.heading_bend_deg = 0.1 * k;
            verdict.evidence.speed_mps = 1.0;
            verdict.evidence.stop = LmStop::converged;
            w.verdict = verdict;
            result.windows.push_back(w);
        }
        return result;
    }

    std::array<int, 2> windows(int first, int last) { return {first, last}; }
}

TEST_CASE("place card: the windows with a flag or without a hold are counted, part by part")
{
    SavedResult result = walk(100, Eigen::Vector3d::Zero());
    result.windows[3].verdict->bent = result.windows[3].verdict->bent_severely = Check::trigger; // one bend, not two
    result.windows[4].verdict->bent = Check::trigger;
    result.windows[4].verdict->bias_high = Check::trigger;
    result.windows[5].readings->information_ratio = 0.001;
    result.windows[6].readings->information_ratio = 0.0001;
    result.windows[6].readings->at_rest = true; // a rest needs no hold
    result.windows[9].verdict->fast = Check::trigger; // outside the place

    const PlaceCard card = place_card(result, {windows(3, 8), windows(1, 2)});
    REQUIRE(card.parts.size() == 2);
    CHECK(card.parts[0].first_window == 3);
    CHECK(card.parts[0].last_window == 8);
    CHECK(card.parts[0].bent == 2);
    CHECK(card.parts[0].bias_high == 1);
    CHECK(card.parts[0].fast == 0);
    CHECK(card.parts[0].not_held == 1);
    CHECK(card.parts[1].bent + card.parts[1].bias_high + card.parts[1].fast + card.parts[1].not_held == 0);
}

TEST_CASE("place card: two passes over a spot, one of them moved by a later stage")
{
    const SavedResult result = walk(6, Eigen::Vector3d(0.0, 0.3, 0.4));
    const PlaceCard card = place_card(result, {windows(1, 3), windows(7, 9)});
    REQUIRE(card.parts.size() == 2);
    REQUIRE((card.parts[0].moved && card.parts[1].moved));
    CHECK(card.parts[0].moved->norm() == doctest::Approx(0.0));
    CHECK((*card.parts[1].moved - *card.parts[0].moved).norm() == doctest::Approx(0.5)); // the two images against each other
    REQUIRE(card.parts[1].largest_m);
    CHECK(*card.parts[1].largest_m == doctest::Approx(0.5));
}

TEST_CASE("place card: what the result does not hold is not measured, never zero")
{
    SavedResult result = walk(6, Eigen::Vector3d(0.0, 0.3, 0.4));
    for (SavedWindow &w : result.windows)
    {
        w.verdict.reset(); // a record of schema 2
        w.readings.reset();
        w.last_position.reset(); // and one read by an older loader
    }
    PlaceCard card = place_card(result, {windows(3, 8)});
    REQUIRE(card.parts.size() == 1);
    CHECK_FALSE(card.parts[0].moved);
    CHECK_FALSE(card.parts[0].largest_m);
    CHECK(card.parts[0].bent + card.parts[0].not_held == 0);

    // nodes the trajectory does not have (a last chunk left out by the save): the others count
    result = walk(4, Eigen::Vector3d(0.0, 0.3, 0.4));
    result.trajectory.resize(6);
    card = place_card(result, {windows(4, 8)});
    REQUIRE(card.parts.at(0).moved);
    CHECK(card.parts[0].moved->norm() == doctest::Approx(0.5));

    CHECK(place_card(result, {windows(50, 60)}).parts.empty());
    result.windows.clear();
    CHECK(place_card(result, {windows(3, 8)}).parts.empty());
}

TEST_CASE("place card: the odometry's own move of a place found again is not told as a later stage's")
{
    // windows 4 to 6 were moved by the odometry after their poses were recorded, no later stage moved anything
    SavedResult result = walk(100, Eigen::Vector3d::Zero());
    for (int k = 3; k <= 5; k++)
    {
        result.windows[k].readings->place_found_again = true;
        result.trajectory[k + 1].pose.translation().y() += 0.6;
    }
    PlaceCard card = place_card(result, {windows(4, 6), windows(3, 7)});
    REQUIRE(card.parts.size() == 2);
    CHECK_FALSE(card.parts[0].moved); // nothing measured, so nothing said
    CHECK_FALSE(card.parts[0].largest_m);
    REQUIRE(card.parts[1].largest_m); // the windows around it still count
    CHECK(*card.parts[1].largest_m == doctest::Approx(0.0));
}

TEST_CASE("place card: the windows a pass lies in, by its times")
{
    const SavedResult result = walk(100, Eigen::Vector3d::Zero());
    CHECK(windows_between(result, start_s + 2.5, start_s + 4.5) == std::array<int, 2>{3, 5});
    CHECK(windows_between(result, start_s + 2.5, start_s + 2.5) == std::array<int, 2>{3, 3});
    CHECK_FALSE(windows_between(result, start_s + 50.0, start_s + 60.0));
    CHECK_FALSE(windows_between(result, start_s - 9.0, start_s - 8.0));
}

// The card's distances and the report's (--probe report) of one run, by two readers from two of its files: the record's
// poses here, the per-term table's handed_last_* there. DMAPPER_CARD_RESULT names a result folder that holds both.
TEST_CASE("place card: the distances of a real result are the report's, window by window" * doctest::skip())
{
    const char *folder = std::getenv("DMAPPER_CARD_RESULT");
    REQUIRE(folder);
    std::filesystem::path params;
    for (const auto &e : std::filesystem::directory_iterator(folder))
        if (e.path().filename().string().rfind("dMapper_params_", 0) == 0)
            params = e.path();
    std::string why;
    const RunResult run = read_run_result(folder, params, std::nullopt);
    const std::vector<WindowMoved> report = hand_off_to_final(run, why);
    INFO(why);
    SavedResultOptions options;
    options.finest_m = options.coarsest_m = 1.0; // the cloud is not looked at
    options.keep_overview = false;               // and the result is left as it is
    synthetic::NullLogger logger;
    const SavedResult saved = read_saved_result(folder, options, nullptr, logger);
    REQUIRE(saved.windows.size() == report.size());
    double largest = 0.0, apart = 0.0;
    std::size_t compared = 0, found_again = 0; // the card leaves the windows of a place found again out
    for (std::size_t k = 0; k < report.size(); k++)
    {
        const PlaceCard card = place_card(saved, {{report[k].window, report[k].window}});
        REQUIRE(card.parts.size() == 1);
        found_again += saved.windows[k].readings && saved.windows[k].readings->place_found_again;
        const std::optional<double> &moved = card.parts[0].largest_m; // of one window: its own
        if (!report[k].distance_m || !moved)
            continue;
        compared++;
        largest = std::max(largest, *moved);
        apart = std::max(apart, std::abs(*moved - *report[k].distance_m));
    }
    MESSAGE(compared << " of " << report.size() << " windows compared, " << found_again << " of a place found again, moved by up to " << largest << " m, apart by up to " << apart << " m");
    CHECK(compared + found_again + 1 >= report.size());
    CHECK(apart < 1e-4);
}
