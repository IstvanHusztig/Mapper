#include "keep_awake.h"

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#endif

bool KeepAwake::set(bool on)
{
    if (on == on_)
        return true;
    on_ = on;
#ifdef _WIN32
    if (on)
        return SetThreadExecutionState(ES_CONTINUOUS | ES_SYSTEM_REQUIRED) != 0;
    SetThreadExecutionState(ES_CONTINUOUS);
    return SetThreadExecutionState(ES_SYSTEM_REQUIRED) != 0; // once: the waiting for sleep begins anew
#else
    return true;
#endif
}
