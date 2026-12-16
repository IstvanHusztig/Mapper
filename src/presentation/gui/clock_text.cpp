#include "clock_text.h"

#include <cstdio>

std::string clock_text(double seconds)
{
    const long long s = seconds > 0.0 ? static_cast<long long>(seconds) : 0;
    char text[32];
    if (s >= 3600)
        std::snprintf(text, sizeof(text), "%lld:%02lld:%02lld", s / 3600, s / 60 % 60, s % 60);
    else
        std::snprintf(text, sizeof(text), "%lld:%02lld", s / 60, s % 60);
    return text;
}
