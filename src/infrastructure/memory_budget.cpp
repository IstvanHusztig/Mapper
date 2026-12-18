#include "memory_budget.h"

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#endif

std::uint64_t free_memory_bytes()
{
#ifdef _WIN32
    MEMORYSTATUSEX status{};
    status.dwLength = sizeof(status);
    if (GlobalMemoryStatusEx(&status))
        return status.ullAvailPhys;
#endif
    return std::uint64_t{4} << 30;
}

std::size_t overview_points_for_memory(std::uint64_t free_bytes)
{
    const std::uint64_t points = free_bytes / 4 / 64;
    std::uint64_t cap = 1000000;
    while (cap * 2 <= points)
        cap *= 2;
    return static_cast<std::size_t>(cap);
}

std::size_t section_points_for_memory(std::uint64_t free_bytes)
{
    return static_cast<std::size_t>(free_bytes / 2 / 96);
}
