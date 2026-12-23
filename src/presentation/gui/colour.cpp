#include "colour.h"

#include <algorithm>
#include <cmath>

namespace
{
    // through five colours at equal distances
    Colour through(const unsigned int (&stops)[5], float position)
    {
        const float at = position * 4.0f;
        const int k = std::min(static_cast<int>(at), 3);
        const float share = at - static_cast<float>(k);
        const auto channel = [&](int shift) {
            const float a = static_cast<float>((stops[k] >> shift) & 255), b = static_cast<float>((stops[k + 1] >> shift) & 255);
            return (a + (b - a) * share) / 255.0f;
        };
        return {channel(16), channel(8), channel(0), 1.0f};
    }
}

float ramp_position(float value, const ValueRange &range)
{
    return range.high > range.low ? std::clamp((value - range.low) / (range.high - range.low), 0.0f, 1.0f) : 0.0f;
}

Colour ramp_colour(ColourMode mode, float position)
{
    const float t = std::clamp(position, 0.0f, 1.0f);
    // of rising lightness, after matplotlib's viridis and plasma, their dark ends lifted off the dark background
    static const unsigned int reflectivity[5] = {0x563a8f, 0x3b628b, 0x21918c, 0x5ec962, 0xfde725};
    static const unsigned int time[5] = {0x4636c4, 0x8e1fb0, 0xcc4778, 0xf89540, 0xf0f921};
    switch (mode)
    {
    case ColourMode::Reflectivity:
    case ColourMode::NormalizedReflectivity:
    case ColourMode::Distance: return through(reflectivity, t);
    case ColourMode::Time: return through(time, t);
    case ColourMode::Height:
    case ColourMode::X:
    case ColourMode::Y: break;
    }
    // blue -> cyan -> green -> yellow -> red
    return {std::clamp(1.5f - std::fabs(4.0f * t - 3.0f), 0.0f, 1.0f), std::clamp(1.5f - std::fabs(4.0f * t - 2.0f), 0.0f, 1.0f),
            std::clamp(1.5f - std::fabs(4.0f * t - 1.0f), 0.0f, 1.0f), 1.0f};
}

Colour pass_colour(std::size_t pass)
{
    // apart from each other also for most people who see colours differently (Okabe and Ito's order, its black left out)
    static constexpr Colour colours[pass_colour_count] = {{0.90f, 0.62f, 0.00f, 1.0f}, {0.34f, 0.71f, 0.91f, 1.0f}, {0.00f, 0.62f, 0.45f, 1.0f},
                                                          {0.94f, 0.89f, 0.26f, 1.0f}, {0.00f, 0.45f, 0.70f, 1.0f}, {0.84f, 0.37f, 0.00f, 1.0f},
                                                          {0.80f, 0.47f, 0.65f, 1.0f}, {0.75f, 0.75f, 0.75f, 1.0f}};
    return colours[pass % pass_colour_count];
}
