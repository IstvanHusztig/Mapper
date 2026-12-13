#include "window_record.h"

RecordedCarry recorded_carry(const WindowLoopCarry &c)
{
    RecordedCarry r;
    r.bias = c.bias;
    r.acc_gravity = c.acc_gravity;
    r.acc_offset_cov = c.acc_offset_cov;
    r.acc_distance = c.acc_distance;
    r.stationary_windows = c.stationary_windows;
    r.map_rebuilds = c.map_rebuilds;
    r.acc_term_windows = c.acc_term_windows;
    r.rest_windows = c.rest_windows;
    r.velocity_valid = c.velocity_valid;
    r.velocity_mean = c.velocity_mean;
    r.velocity_cov = c.velocity_cov;
    r.velocity_time_s = c.velocity_time_s;
    r.first_window_at_rest = c.first_window_at_rest;
    return r;
}

void apply_recorded_carry(const RecordedCarry &r, WindowLoopCarry &c)
{
    c.bias = r.bias;
    c.acc_gravity = r.acc_gravity;
    c.acc_offset_cov = r.acc_offset_cov;
    c.acc_distance = r.acc_distance;
    c.stationary_windows = r.stationary_windows;
    c.map_rebuilds = r.map_rebuilds;
    c.acc_term_windows = r.acc_term_windows;
    c.rest_windows = r.rest_windows;
    c.velocity_valid = r.velocity_valid;
    c.velocity_mean = r.velocity_mean;
    c.velocity_cov = r.velocity_cov;
    c.velocity_time_s = r.velocity_time_s;
    c.first_window_at_rest = r.first_window_at_rest;
}

WindowRecordRow window_record_row(const Window &window, std::size_t w, const WindowLoopCarry &carry, double consecutive_distance)
{
    WindowRecordRow row;
    row.window = w;
    if (!window.timestamps.empty())
    {
        row.first_time_s = window.timestamps.front().first;
        row.last_time_s = window.timestamps.back().first;
    }
    row.nodes = window.poses.size();
    row.poses = window.poses;
    row.motion_model_poses = window.motion_model_poses;
    row.gyro_bias = window.gyro_bias;
    row.velocity = window.velocity;
    row.readings = window.readings;
    row.carry = recorded_carry(carry);
    row.consecutive_distance = consecutive_distance;
    return row;
}

const char *record_end_name(RecordEnd end)
{
    switch (end)
    {
    case RecordEnd::complete:
        return "complete";
    case RecordEnd::cancelled:
        return "cancelled";
    }
    return "?";
}
