#include "window_record.h"

#include <algorithm>
#include <iterator>
#include <utility>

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
    row.gyro_bias = window.gyro_bias;
    row.velocity = window.velocity;
    row.readings = window.readings;
    row.carry = recorded_carry(carry);
    row.consecutive_distance = consecutive_distance;
    return row;
}

WindowRecord continued_record(const WindowRecord &record, std::size_t first, std::vector<WindowRecordRow> rows)
{
    WindowRecord out;
    out.n_windows = record.n_windows;
    out.recording = record.recording;
    out.rows.assign(record.rows.begin(), record.rows.begin() + std::min(first, record.rows.size()));
    out.rows.insert(out.rows.end(), std::make_move_iterator(rows.begin()), std::make_move_iterator(rows.end()));
    return out;
}

std::string why_not_continued(std::size_t first, bool same_settings, int record_schema, bool term_scaled)
{
    if (term_scaled)
        return "a term was scaled";
    if (first == 0)
        return {};
    if (!same_settings)
        return "the odometry settings are not the record's";
    if (record_schema < 3)
        return "the record read has no verdicts (schema " + std::to_string(record_schema) + ")";
    return {};
}

const char *record_end_name(RecordEnd end)
{
    switch (end)
    {
    case RecordEnd::complete:
        return "complete";
    case RecordEnd::cancelled:
        return "cancelled";
    case RecordEnd::merged:
        return "merged";
    }
    return "?";
}

std::optional<RecordEnd> record_end_of(const std::string &name)
{
    for (const RecordEnd end : {RecordEnd::complete, RecordEnd::cancelled, RecordEnd::merged})
        if (name == record_end_name(end))
            return end;
    return std::nullopt;
}

std::string recording_differences(const std::vector<RecordedFile> &recorded, const std::vector<RecordedFile> &now)
{
    if (recorded.size() != now.size())
        return std::to_string(now.size()) + " files where the run read " + std::to_string(recorded.size());
    std::string differing;
    for (std::size_t i = 0; i < now.size(); i++)
        if (now[i].role != recorded[i].role || now[i].bytes != recorded[i].bytes || now[i].sha256 != recorded[i].sha256)
            differing += (differing.empty() ? "" : ", ") + now[i].name + " is not the run's " + recorded[i].name;
    if (differing.empty())
        return {};
    const auto contents = [](const std::vector<RecordedFile> &files) {
        std::vector<std::string> hashes;
        for (const RecordedFile &f : files)
            hashes.push_back(f.sha256);
        std::sort(hashes.begin(), hashes.end());
        return hashes;
    };
    return contents(recorded) == contents(now) ? "the same files in another order" : differing;
}
