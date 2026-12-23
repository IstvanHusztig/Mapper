#pragma once

// The tab of a run that goes, closed (the user, 2026-12-23): a countdown in which Cancel keeps it; at its end the run is
// stopped, and the tab closes when it has. One at a time: only one run goes. Every time is in seconds on one clock.
// Without ImGui, GLFW or OpenGL. Tests: tests/gui_tab_closing_test.cpp.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>

class TabClosing
{
public:
    static constexpr double countdown_s = 5.0;

    // the x of a tab whose run goes; asked again: the countdown goes on
    void ask(std::uint64_t tab, double now)
    {
        if (tab_ != tab)
            *this = TabClosing(tab, now + countdown_s);
    }
    // Cancel: the tab stays and its run goes on; too late once the run is being stopped
    void keep()
    {
        if (!stopping_)
            tab_.reset();
    }
    // the tab counted down or stopping; none: nullopt
    std::optional<std::uint64_t> tab() const { return tab_; }
    bool stopping() const { return stopping_; }
    // what the countdown shows, from 5 to 1; 0 at its end
    int seconds_left(double now) const { return stopping_ ? 0 : static_cast<int>(std::ceil(std::clamp(at_ - now, 0.0, countdown_s))); }
    // when the number shown changes next
    double next_change(double now) const { return at_ - std::max(seconds_left(now) - 1, 0); }

    enum class Step
    {
        Nothing,
        StopRun, // once, at the countdown's end
        Close    // its run has ended: the tab can go
    };
    // once a frame; busy: the tab's run still goes
    Step step(double now, bool busy)
    {
        if (!tab_)
            return Step::Nothing;
        if (!busy) // stopped, or ended by itself in the countdown: nothing is left to ask
        {
            tab_.reset();
            stopping_ = false;
            return Step::Close;
        }
        if (stopping_ || now < at_)
            return Step::Nothing;
        stopping_ = true;
        return Step::StopRun;
    }

    TabClosing() = default;

private:
    TabClosing(std::uint64_t tab, double at) : tab_(tab), at_(at) {}
    std::optional<std::uint64_t> tab_;
    double at_ = 0.0;
    bool stopping_ = false;
};
