#pragma once

// When the GUI draws its next frame (presentation layer): only when something to show has changed. Without ImGui, GLFW
// or OpenGL; every time is in seconds on one clock.

#include <algorithm>
#include <limits>

class FrameSchedule
{
public:
    static constexpr double never = std::numeric_limits<double>::infinity();

    // an input: ImGui may need a few frames to take it in (a press and its release go into different frames)
    void input() { wanted_ = 3; }
    // something else to show
    void request_frame() { wanted_ = std::max(wanted_, 1); }
    // a frame no later than this, though nothing happens until then
    void request_frame_at(double time) { at_ = std::min(at_, time); }

    // call when a frame starts: the requests made so far are answered by it, those made while it is drawn by a later one
    void frame_started(double now)
    {
        last_ = now;
        wanted_ = std::max(wanted_ - 1, 0);
        if (at_ <= now)
            at_ = never;
    }

    // When the next frame is due, or never. During a run at most about 10 frames per second, so the redraw doesn't take
    // time from the processing, unless the user holds a mouse button (drags in the view); and one per second at least,
    // for the elapsed time in the progress window.
    double next_frame(bool running, bool dragging) const
    {
        const double earliest = last_ + (running && !dragging ? 0.1 : 0.01);
        double due = wanted_ > 0 ? earliest : std::max(at_, earliest);
        if (running)
            due = std::min(due, last_ + 1.0);
        return due;
    }

private:
    int wanted_ = 1; // frames to draw as soon as they may be
    double at_ = never;
    double last_ = 0.0; // when the last frame started
};
