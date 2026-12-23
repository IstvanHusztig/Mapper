// The tab of a run that goes, closed: the countdown, its Cancel, the run stopped, the tab gone when it has ended.

#include <doctest/doctest.h>

#include "tab_closing.h"

using Step = TabClosing::Step;

TEST_CASE("tab closing: five seconds counted down, the run stopped once, the tab closed when it has ended")
{
    TabClosing closing;
    CHECK(closing.step(0.0, true) == Step::Nothing);
    closing.ask(7, 100.0);
    CHECK(closing.tab() == 7);
    CHECK(closing.seconds_left(100.0) == 5);
    CHECK(closing.next_change(100.0) == doctest::Approx(101.0));
    closing.ask(7, 102.0); // a second click doesn't start it again
    CHECK(closing.seconds_left(102.5) == 3);
    CHECK(closing.next_change(104.5) == doctest::Approx(105.0));
    CHECK(closing.step(104.9, true) == Step::Nothing);
    CHECK(closing.step(105.0, true) == Step::StopRun);
    CHECK(closing.stopping());
    CHECK(closing.step(105.1, true) == Step::Nothing);
    closing.keep(); // too late
    CHECK(closing.tab() == 7);
    CHECK(closing.step(106.0, false) == Step::Close);
    CHECK_FALSE(closing.tab());
    CHECK_FALSE(closing.stopping());
}

TEST_CASE("tab closing: Cancel keeps the tab and its run; the next try counts from five again")
{
    TabClosing closing;
    closing.ask(7, 100.0);
    closing.keep();
    CHECK_FALSE(closing.tab());
    CHECK(closing.step(200.0, true) == Step::Nothing);
    closing.ask(7, 300.0);
    CHECK(closing.seconds_left(300.0) == 5);
}

TEST_CASE("tab closing: a run that ends by itself in the countdown is not stopped; its tab closes at once")
{
    TabClosing closing;
    closing.ask(7, 100.0);
    CHECK(closing.step(102.0, true) == Step::Nothing);
    CHECK(closing.step(103.0, false) == Step::Close);
    CHECK_FALSE(closing.tab());
}
