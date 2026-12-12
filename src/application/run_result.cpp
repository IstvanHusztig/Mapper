#include "run_result.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <stdexcept>

std::optional<double> ResultWindow::value(const std::string &column) const
{
    const auto it = columns.find(column);
    if (it == columns.end() || it->second.empty())
        return std::nullopt;
    double v = 0.0;
    const std::string &t = it->second;
    const auto r = std::from_chars(t.data(), t.data() + t.size(), v);
    if (r.ec != std::errc() || r.ptr != t.data() + t.size() || !std::isfinite(v))
        return std::nullopt;
    return v;
}

std::string ResultWindow::text(const std::string &column) const
{
    const auto it = columns.find(column);
    return it == columns.end() ? std::string() : it->second;
}

std::vector<ResultNode> place_chunks(const std::vector<ResultChunk> &chunks)
{
    std::vector<ResultNode> out;
    for (size_t c = 0; c < chunks.size(); c++)
        for (const ResultNode &n : chunks[c].nodes)
        {
            ResultNode w = n;
            w.pose = chunks[c].pose * n.pose;
            w.chunk = int(c);
            out.push_back(w);
        }
    std::stable_sort(out.begin(), out.end(), [](const ResultNode &a, const ResultNode &b) { return a.time_s < b.time_s; });
    return out;
}

double printed_half_step(double value, int significant_digits)
{
    if (value == 0.0 || !std::isfinite(value))
        return 0.0;
    return 0.5 * std::pow(10.0, std::floor(std::log10(std::abs(value))) - significant_digits + 1);
}

namespace
{
    // the one node within `half` of time t; throws naming the window otherwise
    size_t one_node(const std::vector<ResultNode> &nodes, double t, double half, int window, const char *which)
    {
        // a little more than the printed half step: the node times themselves were rounded to nanoseconds
        const double tolerance = half * (1.0 + 1e-9) + 1e-9;
        const auto lo = std::lower_bound(nodes.begin(), nodes.end(), t - tolerance,
                                         [](const ResultNode &n, double v) { return n.time_s < v; });
        size_t count = 0, found = 0;
        for (auto it = lo; it != nodes.end() && it->time_s <= t + tolerance; ++it)
        {
            found = size_t(it - nodes.begin());
            count++;
        }
        if (count == 1)
            return found;
        throw std::runtime_error("window " + std::to_string(window) + ": its " + which + " node at " + std::to_string(t) + " s fits " +
                                 std::to_string(count) + " nodes of the trajectory within the precision its time was printed with (" +
                                 std::to_string(half) + " s)");
    }
}

std::vector<WindowNodes> match_windows_to_nodes(const std::vector<ResultWindow> &windows, const std::vector<ResultNode> &trajectory)
{
    std::vector<WindowNodes> out;
    if (windows.empty())
        return out;
    if (trajectory.empty())
        throw std::runtime_error("the result has no trajectory to match the windows to");
    const double origin = trajectory.front().time_s;
    for (const ResultWindow &w : windows)
    {
        WindowNodes m;
        m.window = w.window;
        const double start_half = printed_half_step(w.time_s);
        m.first = one_node(trajectory, origin + w.time_s, start_half, w.window, "first");
        m.last = one_node(trajectory, origin + w.time_s + w.duration_s, start_half + printed_half_step(w.duration_s), w.window, "last");
        out.push_back(m);
    }
    return out;
}
