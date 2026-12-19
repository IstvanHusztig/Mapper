// A click on the view while points behind surfaces are hidden (per-term-probes 10.6n): a click on a trajectory node
// waits for the frame's depths and loses the node a surface covers.

#include <doctest/doctest.h>

#include "click_gate.h"

namespace
{
    const NodePick node{0, 7};
    const auto covered = [](const NodePick &) { return true; };
    const auto in_sight = [](const NodePick &) { return false; };

    ViewClick click_on(std::optional<NodePick> picked, bool menu = false)
    {
        return {Eigen::Vector2f(100.0f, 50.0f), menu, picked, {}};
    }
} // namespace

TEST_CASE("click gate: without the hiding a click passes at once, with its node")
{
    ClickGate gate;
    const std::optional<ViewClick> passed = gate.pass(click_on(node), false);
    REQUIRE(passed);
    REQUIRE(passed->node);
    CHECK(passed->node->node == 7);
    CHECK_FALSE(gate.answer(covered)); // nothing waits
    CHECK_FALSE(gate.take_answered());
}

TEST_CASE("click gate: a click beside the trajectory passes at once with the hiding on")
{
    ClickGate gate;
    const std::optional<ViewClick> passed = gate.pass(click_on(std::nullopt, true), true);
    REQUIRE(passed);
    CHECK(passed->menu);
    CHECK_FALSE(passed->node);
    CHECK_FALSE(gate.answer(covered));
}

TEST_CASE("click gate: with the hiding a click on a node waits for the frame and keeps a node in sight")
{
    ClickGate gate;
    CHECK_FALSE(gate.pass(click_on(node, true), true));
    CHECK_FALSE(gate.take_answered()); // the frame has not answered yet
    CHECK(gate.answer(in_sight));
    const std::optional<ViewClick> answered = gate.take_answered();
    REQUIRE(answered);
    CHECK(answered->menu);
    CHECK(answered->at.x() == 100.0f);
    REQUIRE(answered->node);
    CHECK(answered->node->node == 7);
    CHECK_FALSE(gate.take_answered()); // acted on once
    CHECK_FALSE(gate.answer(in_sight));
}

TEST_CASE("click gate: a node a surface covers is not taken; the click itself is kept")
{
    ClickGate gate;
    CHECK_FALSE(gate.pass(click_on(node), true));
    CHECK(gate.answer(covered));
    const std::optional<ViewClick> answered = gate.take_answered();
    REQUIRE(answered);
    CHECK_FALSE(answered->node);
    CHECK_FALSE(answered->menu);
}

TEST_CASE("click gate: with the nearest node covered the click takes the next nearest in sight")
{
    ViewClick click = click_on(node, true);
    click.others = {{0, 8}, {0, 6}, {0, 9}};
    ClickGate gate;
    CHECK_FALSE(gate.pass(click, true));
    CHECK(gate.answer([](const NodePick &n) { return n.node >= 7 && n.node <= 8; }));
    std::optional<ViewClick> answered = gate.take_answered();
    REQUIRE(answered);
    REQUIRE(answered->node);
    CHECK(answered->node->node == 6);

    // all covered: none, and the click is kept
    CHECK_FALSE(gate.pass(click, true));
    CHECK(gate.answer(covered));
    answered = gate.take_answered();
    REQUIRE(answered);
    CHECK_FALSE(answered->node);
}

TEST_CASE("click gate: after a reset no click waits and none is acted on")
{
    ClickGate waiting;
    CHECK_FALSE(waiting.pass(click_on(node), true));
    waiting.reset();
    CHECK_FALSE(waiting.answer(in_sight));
    CHECK_FALSE(waiting.take_answered());

    ClickGate answered;
    CHECK_FALSE(answered.pass(click_on(node), true));
    CHECK(answered.answer(in_sight));
    answered.reset();
    CHECK_FALSE(answered.take_answered());
}
