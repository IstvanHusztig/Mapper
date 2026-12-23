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

TEST_CASE("place card: the odometry's counts and worst values, each with its window")
{
    SavedResult result = walk(100, Eigen::Vector3d::Zero());
    result.windows[3].verdict->bent = result.windows[3].verdict->bent_severely = Check::trigger;
    result.windows[3].verdict->evidence.roll_bend_deg = -12.0; // the largest of the three axes, whatever its sign
    result.windows[4].verdict->bent = Check::trigger;
    result.windows[4].verdict->evidence.stop = LmStop::time_limit;
    result.windows[5].readings->information_ratio = 0.001;
    result.windows[5].verdict->evidence.speed_mps = 1.7;
    result.windows[6].readings->information_ratio = 0.0001;
    result.windows[6].readings->at_rest = true;
    result.windows[9].verdict->fast = Check::trigger; // outside the place

    const PlaceCard card = place_card(result, {windows(3, 8)});
    CHECK(card.no_record.empty());
    const CardOdometry &o = card.odometry;
    CHECK(o.windows == 6);
    CHECK(o.judged == 6);
    CHECK(o.bent_severely == 1);
    CHECK(o.bent == 1);
    CHECK(o.fast == 0);
    REQUIRE(o.largest_bend_deg);
    CHECK(o.largest_bend_deg->value == 12.0);
    CHECK(o.largest_bend_deg->window == 4);
    REQUIRE(o.highest_speed_mps);
    CHECK(o.highest_speed_mps->window == 6);
    REQUIRE(o.lowest_information_ratio);
    CHECK(o.lowest_information_ratio->window == 6); // the one at rest does not count
    CHECK(o.held == 4);
    CHECK(o.not_held == 1);
    CHECK(o.at_rest == 1);
    CHECK(o.converged == 5);
    CHECK(o.time_limit == 1);
    REQUIRE(card.parts.size() == 1);
    CHECK(card.parts[0].first_window == 3);
    CHECK(card.parts[0].last_window == 8);
}

TEST_CASE("place card: two passes over a spot, one of them moved by a later stage")
{
    const SavedResult result = walk(6, Eigen::Vector3d(0.0, 0.3, 0.4));
    const PlaceCard card = place_card(result, {windows(1, 3), windows(7, 9)});
    REQUIRE(card.parts.size() == 2);
    REQUIRE(card.parts[0].moved.largest_m);
    CHECK(card.parts[0].moved.largest_m->value == doctest::Approx(0.0));
    const CardMoved &second = card.parts[1].moved;
    REQUIRE(second.largest_m);
    CHECK(second.largest_m->value == doctest::Approx(0.5));
    REQUIRE((second.first_m && second.last_m));
    CHECK(second.first_m->value == doctest::Approx(0.5));
    CHECK(second.first_m->window == 7);
    CHECK(second.last_m->value == doctest::Approx(0.5));
    CHECK(second.last_m->window == 9);
    REQUIRE(second.largest_step_m);
    CHECK(second.largest_step_m->value == doctest::Approx(0.0)); // carried as a whole: moved before it, not in it
    REQUIRE((card.parts[0].moved.mean && second.mean));
    CHECK((*second.mean - *card.parts[0].moved.mean).norm() == doctest::Approx(0.5)); // the two images against each other
    CHECK(card.odometry.windows == 6);
    CHECK(card.later == std::vector<CardStage>{CardStage::LoopClosure});
}

TEST_CASE("place card: a move that comes inside the place is a step at its window; a turn of the move is one too")
{
    SavedResult result = walk(6, Eigen::Vector3d(0.0, 0.3, 0.4));
    CardMoved moved = place_card(result, {windows(3, 9)}).parts.at(0).moved;
    REQUIRE(moved.first_m);
    CHECK(moved.first_m->value == doctest::Approx(0.0));
    REQUIRE(moved.largest_step_m);
    CHECK(moved.largest_step_m->value == doctest::Approx(0.5));
    CHECK(moved.largest_step_m->window == 6);

    // moved as far, but to the other side: the distance stays 0.5 m, the walk is torn by 1 m
    result = walk(1, Eigen::Vector3d(0.0, 0.5, 0.0));
    for (std::size_t n = 6; n < result.trajectory.size(); n++)
        result.trajectory[n].pose.translation().y() = -0.5;
    moved = place_card(result, {windows(3, 9)}).parts.at(0).moved;
    CHECK(moved.largest_m->value == doctest::Approx(0.5));
    CHECK(moved.largest_step_m->value == doctest::Approx(1.0));
}

TEST_CASE("place card: what the result does not hold is not measured, never zero")
{
    SavedResult result = walk(6, Eigen::Vector3d(0.0, 0.3, 0.4));
    result.settings.use_consistency = true;
    for (SavedWindow &w : result.windows)
    {
        w.verdict.reset();       // a record of schema 2
        w.last_position.reset(); // and one read by an older loader
    }
    PlaceCard card = place_card(result, {windows(3, 8)});
    CHECK(card.odometry.windows == 6);
    CHECK(card.odometry.judged == 0);
    CHECK_FALSE(card.odometry.largest_bend_deg);
    REQUIRE(card.parts.size() == 1);
    CHECK_FALSE(card.parts[0].moved.largest_m);
    CHECK_FALSE(card.parts[0].moved.first_m);
    CHECK(card.later.size() == 2);

    // a node the trajectory does not have (a last chunk left out by the save)
    result = walk(100, Eigen::Vector3d::Zero());
    result.trajectory.resize(6);
    const CardMoved moved = place_card(result, {windows(3, 8)}).parts.at(0).moved;
    REQUIRE(moved.largest_m);
    CHECK(moved.largest_m->window <= 5);

    CHECK(place_card(result, {windows(50, 60)}).parts.empty());

    result.windows.clear();
    result.record_note = "the record is partial";
    card = place_card(result, {windows(3, 8)});
    CHECK(card.no_record == "the record is partial");
    CHECK(card.odometry.windows == 0);

    result.settings_read = false;
    CHECK_FALSE(place_card(result, {}).settings_read);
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
    std::size_t compared = 0;
    for (std::size_t k = 0; k < report.size(); k++)
    {
        const PlaceCard card = place_card(saved, {{report[k].window, report[k].window}});
        REQUIRE(card.parts.size() == 1);
        const std::optional<CardValue> &moved = card.parts[0].moved.first_m;
        if (!report[k].distance_m || !moved)
            continue;
        compared++;
        largest = std::max(largest, moved->value);
        apart = std::max(apart, std::abs(moved->value - *report[k].distance_m));
    }
    MESSAGE(compared << " of " << report.size() << " windows compared, moved by up to " << largest << " m, apart by up to " << apart << " m");
    CHECK(compared + 1 >= report.size());
    CHECK(apart < 1e-4);
}
