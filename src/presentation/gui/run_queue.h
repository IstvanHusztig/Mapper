#pragma once

// The Processing tabs waiting for their run (design D38): runs go one after the other in the order Start was pressed.
// Tests: tests/gui_run_queue_test.cpp.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

class RunQueue
{
public:
    // at the end; a tab already waiting keeps its place
    void add(std::uint64_t tab)
    {
        if (place(tab) == 0)
            waiting_.push_back(tab);
    }
    // false if it was not waiting
    bool take_out(std::uint64_t tab) { return std::erase(waiting_, tab) > 0; }
    // the next to run, taken off the queue; none when it is empty
    std::optional<std::uint64_t> next()
    {
        if (waiting_.empty())
            return std::nullopt;
        const std::uint64_t tab = waiting_.front();
        waiting_.erase(waiting_.begin());
        return tab;
    }
    // 1 for the next to run, 2 for the one after it ...; 0: not waiting
    std::size_t place(std::uint64_t tab) const
    {
        const auto it = std::find(waiting_.begin(), waiting_.end(), tab);
        return it == waiting_.end() ? 0 : static_cast<std::size_t>(it - waiting_.begin()) + 1;
    }
    std::size_t size() const { return waiting_.size(); }

private:
    std::vector<std::uint64_t> waiting_;
};
