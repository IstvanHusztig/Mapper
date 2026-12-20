#include <doctest/doctest.h>

#include "node_facts.h"
#include "run_view.h"

#include <loop_closure.h>

// What the view knows of the trajectory's windows: their colours, and the picked node's facts.

namespace
{
    WindowVerdict verdict(int window, bool bent)
    {
        WindowVerdict v;
        v.evidence.window = window;
        v.evidence.speed_mps = 1.25;
        v.bent = bent ? Check::trigger : Check::clear;
        return v;
    }

    Window window_of(double information_ratio, bool at_rest = false)
    {
        Window w;
        w.readings = WindowReadings();
        w.readings->information_ratio = information_ratio;
        w.readings->duration_s = 0.4;
        w.readings->at_rest = at_rest;
        return w;
    }

    std::string reading(const NodeFacts &facts, const std::string &name)
    {
        for (const auto &[n, value] : facts.readings)
            if (n == name)
                return value;
        return "no such reading";
    }
}

TEST_CASE("gui windows: what a run found, and the colour it gives")
{
    LoopOdometryRule rule;
    rule.weak_ratio = 0.05;
    // held, not held, not held but at rest, not held and flagged, without readings, held and not judged (a cancelled run)
    const std::vector<Window> windows = {window_of(0.06), window_of(0.04), window_of(0.04, true), window_of(0.04), Window(), window_of(0.5)};
    const auto found = found_windows(windows, {verdict(1, false), verdict(2, false), verdict(3, false), verdict(4, true), verdict(5, false), verdict(99, true)}, rule);
    REQUIRE(found.size() == 6);
    CHECK(found[0].lidar == LidarHold::Held);
    CHECK(found[1].lidar == LidarHold::NotHeld);
    CHECK(found[2].lidar == LidarHold::AtRest);
    CHECK(found[4].lidar == LidarHold::NotMeasured);
    CHECK(window_state(found[0]) == WindowState::Good);
    CHECK(window_state(found[1]) == WindowState::Warning);
    CHECK(window_state(found[2]) == WindowState::Good);
    CHECK(window_state(found[3]) == WindowState::Warning);
    CHECK(window_state(found[4]) == WindowState::Good);
    CHECK(window_state(found[5]) == WindowState::NotJudged);
    SessionWindow severe = found[3];
    severe.verdict->bent_severely = Check::trigger;
    CHECK(window_state(severe) == WindowState::Bad);
}

TEST_CASE("gui windows: the picked node's facts")
{
    Session session;
    session.windows.resize(2);
    session.windows[1].verdict = verdict(2, true);
    session.windows[1].verdict->bent_severely = Check::trigger;
    session.windows[1].verdict->bias_high = Check::trigger;
    session.windows[1].lidar = LidarHold::NotHeld;
    const NodeFacts facts = node_facts(session, {Eigen::Vector3f::Zero(), 1, 63.44f});
    CHECK(facts.window == "Window 2");
    CHECK(facts.time == "1:03.4");
    CHECK(reading(facts, "Flags") == "bent severely, gyro bias high");
    CHECK(reading(facts, "LiDAR held the travel") == "no");
    CHECK(reading(facts, "Speed") == "1.25 m/s");
    CHECK(reading(facts, "Velocity chi2") == "not measured");
    CHECK(node_facts(session, {Eigen::Vector3f::Zero(), 1, 59.97f}).time == "1:00.0");
}

TEST_CASE("gui windows: a picked node's distances, walked and straight from the start")
{
    // 3 m out, 4 m to the side, then back to the start
    Session session;
    const std::vector<Eigen::Vector3f> corners = {{1.0f, 1.0f, 0.0f}, {4.0f, 1.0f, 0.0f}, {4.0f, 5.0f, 0.0f}, {1.0f, 1.0f, 0.0f}};
    for (std::size_t i = 0; i < corners.size(); i++)
        session.add_node({corners[i], 0, static_cast<float>(i)});
    const auto at = [&](std::size_t i) { return node_facts(session, session.nodes()[i]); };
    CHECK(reading(at(0), "Walked") == "0.0 m");
    CHECK(reading(at(2), "Walked") == "7.0 m");
    CHECK(reading(at(2), "From the start, straight") == "5.0 m");
    CHECK(reading(at(3), "Walked") == "12.0 m");
    CHECK(reading(at(3), "From the start, straight") == "0.0 m");
}

TEST_CASE("gui windows: a picked node whose window has no readings")
{
    const NodeFacts facts = node_facts(Session(), {Eigen::Vector3f::Zero(), 7, 2.0f});
    CHECK(facts.window == "Window 8");
    CHECK(facts.time == "0:02.0");
    REQUIRE(!facts.readings.empty());
    for (const auto &[name, value] : facts.readings)
        CHECK(value == "not measured");
}
