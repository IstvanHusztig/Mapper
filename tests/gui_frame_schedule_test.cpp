#include <doctest/doctest.h>

#include "frame_schedule.h"

// When the GUI draws: only when something changed, and at most about 10 times per second during a run.

namespace
{
    // frames drawn from now on up to `end`, as the frame loop draws them
    int frames_until(FrameSchedule &schedule, double end, bool running, bool dragging = false)
    {
        int frames = 0;
        for (double due = schedule.next_frame(running, dragging); due <= end; due = schedule.next_frame(running, dragging))
        {
            schedule.frame_started(due);
            frames++;
        }
        return frames;
    }
}

TEST_CASE("gui frame schedule: without a run and without an input nothing is drawn")
{
    FrameSchedule schedule;
    CHECK(frames_until(schedule, 1.0, false) == 1); // the first frame
    CHECK(schedule.next_frame(false, false) == FrameSchedule::never);

    schedule.input();
    CHECK(frames_until(schedule, 60.0, false) == 3);
    schedule.request_frame_at(61.0);
    CHECK(schedule.next_frame(false, false) == doctest::Approx(61.0));
    CHECK(frames_until(schedule, 120.0, false) == 1);
    CHECK(schedule.next_frame(false, false) == FrameSchedule::never);
}

TEST_CASE("gui frame schedule: during a run at most about 10 frames per second, except while the user drags")
{
    FrameSchedule schedule;
    schedule.frame_started(100.0);
    CHECK(frames_until(schedule, 109.95, true) == 9); // nothing but the elapsed time: one per second

    // the run reports faster than the window may redraw: every frame is followed by a request
    const auto frames_in_a_second = [&](double from, bool dragging) {
        schedule.frame_started(from);
        int frames = 0;
        for (;;)
        {
            schedule.request_frame();
            const double due = schedule.next_frame(true, dragging);
            if (due > from + 1.0)
                return frames;
            schedule.frame_started(due);
            frames++;
        }
    };
    const int capped = frames_in_a_second(200.0, false);
    CHECK(capped >= 9);
    CHECK(capped <= 10);
    CHECK(frames_in_a_second(300.0, true) > 50);
}
