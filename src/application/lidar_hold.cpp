#include "lidar_hold.h"

#include "loop_closure.h"

LidarHold lidar_hold(const WindowReadings &readings, const LoopOdometryRule &rule)
{
    if (readings.at_rest)
        return LidarHold::AtRest;
    if (!loop_window_weak(readings, rule))
        return LidarHold::Held;
    if (readings.place_found_again)
        return LidarHold::PlaceFoundAgain;
    return readings.pattern_measured ? LidarHold::ByPattern : LidarHold::NotHeld;
}
