// The PC stays awake while scans are copied or processed (src/infrastructure/keep_awake).

#include <doctest/doctest.h>

#include <keep_awake.h>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>

namespace
{
// what this thread asks of Windows; asking changes nothing
bool asked_to_stay_awake()
{
    const EXECUTION_STATE before = SetThreadExecutionState(ES_CONTINUOUS);
    SetThreadExecutionState(before | ES_CONTINUOUS);
    return (before & ES_SYSTEM_REQUIRED) != 0;
}
} // namespace

TEST_CASE("keep awake: Windows is asked while it is on, and no longer once it is off or gone")
{
    CHECK_FALSE(asked_to_stay_awake());
    {
        KeepAwake awake;
        CHECK(awake.set(true));
        CHECK(awake.set(true));
        CHECK(asked_to_stay_awake());
        CHECK(awake.set(false));
        CHECK_FALSE(asked_to_stay_awake());
        CHECK(awake.set(true));
        CHECK(asked_to_stay_awake());
    }
    CHECK_FALSE(asked_to_stay_awake());
}
#endif
