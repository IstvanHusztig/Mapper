#pragma once

struct LoopOdometryRule; // loop_closure.h: not included, the view needs only the names below
struct WindowReadings;   // window.h

// what held a window's travel
enum class LidarHold
{
    NotMeasured,
    Held,
    NotHeld,
    ByPattern, // not by the scans' shape, by the surfaces' reflectivity
    PlaceFoundAgain, // not at all, but the path was moved onto what was seen before
    AtRest
};

LidarHold lidar_hold(const WindowReadings &readings, const LoopOdometryRule &rule);
