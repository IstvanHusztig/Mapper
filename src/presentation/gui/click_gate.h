#pragma once

// A click on the view while points behind surfaces are hidden (presentation layer; per-term-probes 10.6n), without
// ImGui, GLFW or OpenGL. A trajectory node a surface covers is not seen, so a click there must not take it; whether a
// surface covers it is known only once the frame's clouds are drawn. A click with a node therefore waits for the
// frame's depths and is acted on in the next frame; every other click passes at once. It takes the nearest node in
// sight: among leaves or behind a thin rail the very nearest one is often covered while its neighbours are seen.

#include "scene.h"

#include <Eigen/Core>

#include <algorithm>
#include <optional>
#include <utility>
#include <vector>

// a click on the view with the trajectory node under it, and the other nodes within reach, the next nearest first
struct ViewClick
{
    Eigen::Vector2f at = Eigen::Vector2f::Zero();
    bool menu = false; // the right button: it opens the marks menu
    std::optional<NodePick> node;
    std::vector<NodePick> others;
};

class ClickGate
{
public:
    // the click answered since the last call, to act on now; ask before taking a new click from the input
    std::optional<ViewClick> take_answered() { return std::exchange(answered_, std::nullopt); }

    // A new click: handed back to act on at once, or kept until answer() when it has a node and the hiding is on. A
    // click kept before and not answered yet gives way to it.
    std::optional<ViewClick> pass(const ViewClick &click, bool hiding)
    {
        if (!click.node || !hiding)
            return click;
        waiting_ = click;
        return std::nullopt;
    }

    // After the frame's clouds are drawn: the waiting click takes the first of its nodes that no surface covers
    // (covered(node)), none if all are covered.
    // True when a click was answered: another frame is needed, which takes it with take_answered().
    template <typename Covered>
    bool answer(const Covered &covered)
    {
        if (!waiting_)
            return false;
        if (covered(*waiting_->node))
        {
            const auto seen = std::find_if(waiting_->others.begin(), waiting_->others.end(), [&](const NodePick &node) { return !covered(node); });
            waiting_->node = seen == waiting_->others.end() ? std::nullopt : std::optional<NodePick>(*seen);
        }
        answered_ = std::exchange(waiting_, std::nullopt);
        return true;
    }

    // the clicks belong to something else now (the crosshair): none waits, none is acted on
    void reset()
    {
        waiting_.reset();
        answered_.reset();
    }

private:
    std::optional<ViewClick> waiting_, answered_;
};
