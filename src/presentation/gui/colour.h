#pragma once

// How the point cloud is coloured (presentation layer), without ImGui, GLFW or OpenGL: the quantity, and its ramp.

#include "theme.h"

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

// the colour of a spot's n-th pass (10.5, D39): this many that differ, then again from the first
constexpr std::size_t pass_colour_count = 8;
Colour pass_colour(std::size_t pass);
