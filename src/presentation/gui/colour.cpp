#include "colour.h"

#include <iterator>
#include <limits>
#include <vector>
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

namespace
{
    // OKLab (B. Ottosson): equal distances look about equally different
    using Lab = std::array<float, 3>;
    Lab oklab(const Colour &c)
    {
        const auto linear = [](float v) { return v <= 0.04045f ? v / 12.92f : std::pow((v + 0.055f) / 1.055f, 2.4f); };
        const float r = linear(c.r), g = linear(c.g), b = linear(c.b);
        const float l = std::cbrt(0.4122214708f * r + 0.5363325363f * g + 0.0514459929f * b);
        const float m = std::cbrt(0.2119034982f * r + 0.6806995451f * g + 0.1073969566f * b);
        const float s = std::cbrt(0.0883024619f * r + 0.2817188376f * g + 0.6299787005f * b);
        return {0.2104542553f * l + 0.7936177850f * m - 0.0040720468f * s, 1.9779984951f * l - 2.4285922050f * m + 0.4505937099f * s,
                0.0259040371f * l + 0.7827717662f * m - 0.8086757660f * s};
    }
    float distance(const Lab &x, const Lab &y) { return std::hypot(x[0] - y[0], x[1] - y[1], x[2] - y[2]); }
}

float difference(const Colour &a, const Colour &b)
{
    return distance(oklab(a), oklab(b));
}

std::array<Colour, pass_colour_count> pass_colours(const Theme &theme)
{
    // blue, light blue, cyan, violet, lavender, pink, magenta, white, yellow, brown, navy, teal, grey, black, purple, rose
    static constexpr Colour candidates[] = {{0.30f, 0.55f, 1.00f}, {0.45f, 0.80f, 1.00f}, {0.00f, 0.90f, 0.95f}, {0.55f, 0.30f, 0.95f},
                                            {0.75f, 0.70f, 1.00f}, {1.00f, 0.55f, 0.85f}, {0.90f, 0.10f, 0.75f}, {1.00f, 1.00f, 1.00f},
                                            {1.00f, 0.95f, 0.30f}, {0.60f, 0.42f, 0.25f}, {0.10f, 0.15f, 0.70f}, {0.00f, 0.45f, 0.55f},
                                            {0.60f, 0.60f, 0.60f}, {0.05f, 0.05f, 0.05f}, {0.40f, 0.05f, 0.55f}, {1.00f, 0.80f, 0.85f}};
    constexpr std::size_t count = std::size(candidates);
    std::array<Lab, count> labs; // each colour is converted once: this is asked every frame
    std::transform(std::begin(candidates), std::end(candidates), labs.begin(), oklab);
    std::array<float, count> apart; // of each candidate, to the nearest colour taken
    apart.fill(std::numeric_limits<float>::max());
    const auto take = [&](const Lab &taken) {
        for (std::size_t k = 0; k < count; k++)
            apart[k] = std::min(apart[k], distance(labs[k], taken));
    };
    for (const Colour &used : {theme.trajectory, theme.window_good, theme.window_warning, theme.window_bad, theme.view})
        take(oklab(used));
    std::array<Colour, pass_colour_count> chosen;
    for (Colour &colour : chosen) // the one that differs most from all taken so far
    {
        const std::size_t best = static_cast<std::size_t>(std::max_element(apart.begin(), apart.end()) - apart.begin());
        colour = candidates[best];
        take(labs[best]);
    }
    return chosen;
}
