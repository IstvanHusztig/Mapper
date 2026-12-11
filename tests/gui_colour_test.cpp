#include <doctest/doctest.h>

#include "colour.h"

#include <initializer_list>

// The point cloud's colours: the place of a value in its range, and the ramps.

TEST_CASE("gui colour: a value's place in the range, clamped outside it")
{
    const ValueRange range{-2.0f, 6.0f};
    CHECK(ramp_position(-2.0f, range) == doctest::Approx(0.0f));
    CHECK(ramp_position(2.0f, range) == doctest::Approx(0.5f));
    CHECK(ramp_position(6.0f, range) == doctest::Approx(1.0f));
    CHECK(ramp_position(-50.0f, range) == 0.0f);
    CHECK(ramp_position(50.0f, range) == 1.0f);
    CHECK(ramp_position(3.0f, ValueRange{1.0f, 1.0f}) == 0.0f); // no range
}

TEST_CASE("gui colour: the ramps' ends and middles, clamped outside")
{
    const auto is = [](const Colour &c, float r, float g, float b) {
        CHECK(c.r == doctest::Approx(r).epsilon(0.01));
        CHECK(c.g == doctest::Approx(g).epsilon(0.01));
        CHECK(c.b == doctest::Approx(b).epsilon(0.01));
    };
    // the height's as it always was: dark blue, green, dark red
    is(ramp_colour(ColourMode::Height, 0.0f), 0.0f, 0.0f, 0.5f);
    is(ramp_colour(ColourMode::Height, 0.5f), 0.5f, 1.0f, 0.5f);
    is(ramp_colour(ColourMode::Height, 1.0f), 0.5f, 0.0f, 0.0f);
    is(ramp_colour(ColourMode::Reflectivity, 0.5f), 0x21 / 255.0f, 0x91 / 255.0f, 0x8c / 255.0f);
    is(ramp_colour(ColourMode::Time, 0.5f), 0xcc / 255.0f, 0x47 / 255.0f, 0x78 / 255.0f);
    for (const ColourMode mode : {ColourMode::Height, ColourMode::X, ColourMode::Y, ColourMode::Reflectivity, ColourMode::Time, ColourMode::Distance})
    {
        const Colour low = ramp_colour(mode, 0.0f), high = ramp_colour(mode, 1.0f);
        is(ramp_colour(mode, -3.0f), low.r, low.g, low.b);
        is(ramp_colour(mode, 3.0f), high.r, high.g, high.b);
        // every ramp's two ends differ
        CHECK(contrast(low, high) > 1.05);
    }
}
