#pragma once

// How the point cloud is coloured (presentation layer), without ImGui, GLFW or OpenGL: the quantity, and its ramp.

#include "theme.h"

#include <array>
#include <cstddef>

enum class ColourMode
{
    Height,
    X,
    Y,
    Reflectivity, // as recorded
    Time,         // since the recording's start
    Distance,     // from the sensor when it was measured
    NormalizedReflectivity // for the angle of incidence, as the result's intensity (change reflectivity-normalization)
};

// the values at a ramp's ends
struct ValueRange
{
    float low = 0.0f, high = 1.0f;
};

// where a value is in a range, 0 to 1; outside it the nearer end
float ramp_position(float value, const ValueRange &range);
// a mode's ramp, at 0 to 1
Colour ramp_colour(ColourMode mode, float position);

// The first colours of a spot's passes (10.5b): this many, then again from the first. Chosen against the theme's
// trajectory colours and the view's background: a pass's part of the trajectory is drawn in them beside the rest of it.
constexpr std::size_t pass_colour_count = 8;
std::array<Colour, pass_colour_count> pass_colours(const Theme &theme);

// how different two colours look: their distance in OKLab, 0 to about 1
float difference(const Colour &a, const Colour &b);
