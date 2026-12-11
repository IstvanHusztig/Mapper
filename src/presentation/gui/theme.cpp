#include "theme.h"

#include <algorithm>
#include <cmath>

namespace
{
    constexpr Colour hex(unsigned int rgb, float a = 1.0f)
    {
        return {static_cast<float>((rgb >> 16) & 255) / 255.0f, static_cast<float>((rgb >> 8) & 255) / 255.0f, static_cast<float>(rgb & 255) / 255.0f, a};
    }

    const Theme dark_theme = {
        hex(0x0f1216), hex(0x0b0e12), hex(0x151a20), hex(0x1b2129), hex(0x262e38), hex(0x16294a), hex(0x090b0e),
        hex(0xe6e9ee), hex(0x9aa4b2), hex(0x4c8dff), hex(0x08111f), hex(0x4cc38a), hex(0xf2b84b), hex(0xff6b6b),
        hex(0xff8a3d), {hex(0xff6b6b), hex(0x4cc38a), hex(0x4c8dff)}, hex(0xc4cbd5), hex(0xe6e9ee, 0.55f),
        hex(0x2c62c8), hex(0xffd166), hex(0xff5a5a)};

    const Theme light_theme = {
        hex(0xeef0f3), hex(0xe6e9ed), hex(0xffffff), hex(0xf6f7f9), hex(0xd6dbe1), hex(0xe3ecfc), hex(0xf7f8fa),
        hex(0x1b1f24), hex(0x5b6472), hex(0x1f5fd6), hex(0xffffff), hex(0x1e7b4f), hex(0x9a6400), hex(0xc62828),
        hex(0xc2410c), {hex(0xc62828), hex(0x1e7b4f), hex(0x1f5fd6)}, hex(0x3b434e), hex(0x1b1f24, 0.55f),
        hex(0x4a86e8), hex(0x8a5a00), hex(0x8f0018)};

    double luminance(const Colour &c)
    {
        const auto linear = [](double v) { return v <= 0.04045 ? v / 12.92 : std::pow((v + 0.055) / 1.055, 2.4); };
        return 0.2126 * linear(c.r) + 0.7152 * linear(c.g) + 0.0722 * linear(c.b);
    }
}

const Theme &theme(bool dark)
{
    return dark ? dark_theme : light_theme;
}

double contrast(const Colour &a, const Colour &b)
{
    const double la = luminance(a), lb = luminance(b);
    return (std::max(la, lb) + 0.05) / (std::min(la, lb) + 0.05);
}
