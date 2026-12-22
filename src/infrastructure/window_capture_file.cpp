#include "window_capture_file.h"
#include "binary_io.h"
#include "odometry_snapshot_file.h"

#include <algorithm>
#include <cstring>
#include <functional>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace
{
    using binary_io::Reader;
    using binary_io::Writer;

    constexpr char MAGIC[8] = {'D', 'M', 'C', 'A', 'P', 'T', '0', '1'};
    // 2: the carry's velocity-offset cross block (change honest-inertial-carry; its layer 2 was removed 2026-11-25, the
    // block is written as zeros and dropped on reading); format 1 is still read
    constexpr std::uint32_t FORMAT_VERSION = 3; // 3: gyro_bias_from_rests of the capturing run, at the end
    constexpr std::uint32_t OLDEST_READ_VERSION = 1;

    // everything a window needs, beyond what the snapshot's window record holds
    void write_full_window(Writer &w, const Window &win)
    {
        binary_io::write_window(w, win);
        w.matrix(win.imu_motion_from_previous.matrix());
    }

    bool read_full_window(Reader &r, Window &win)
    {
        if (!binary_io::read_window(r, win))
            return false;
        r.matrix(win.imu_motion_from_previous.matrix());
        return r.ok();
    }

    void write_point(Writer &w, const Point3Di &p)
    {
        w.matrix(p.point);
        w.value(p.timestamp);
        w.value(p.intensity);
        w.value(p.index_pose);
        w.value(p.lidarid);
        w.value(p.index_point);
    }

    void read_point(Reader &r, Point3Di &p)
    {
        r.matrix(p.point);
        r.value(p.timestamp);
        r.value(p.intensity);
        r.value(p.index_pose);
        r.value(p.lidarid);
        r.value(p.index_point);
    }

    // a cell with every stored field, so a replay matches without recomputing anything
    void write_buckets(Writer &w, const NDTBucketMapType &buckets)
    {
        w.value(static_cast<std::uint64_t>(buckets.size()));
        for (const auto &[key, b] : buckets)
        {
            w.value(key);
            w.value(b.index_begin);
            w.value(b.index_end);
            w.value(b.number_of_points);
            w.matrix(b.mean);
            w.matrix(b.cov);
            w.matrix(b.normal_vector);
            w.matrix(b.cov_inverse);
            w.value(b.inverse_computed);
            w.value(b.inverse_usable);
        }
    }

    bool read_buckets(Reader &r, NDTBucketMapType &buckets)
    {
        std::uint64_t n = 0;
        r.value(n);
        if (!r.ok() || n > 1000000000ULL)
            return false;
        buckets.clear();
        buckets.reserve(static_cast<size_t>(n));
        for (std::uint64_t i = 0; i < n; i++)
        {
            std::uint64_t key = 0;
            NdtBucket b;
            r.value(key);
            r.value(b.index_begin);
            r.value(b.index_end);
            r.value(b.number_of_points);
            r.matrix(b.mean);
            r.matrix(b.cov);
            r.matrix(b.normal_vector);
            r.matrix(b.cov_inverse);
            r.value(b.inverse_computed);
            r.value(b.inverse_usable);
            buckets.emplace(key, b);
        }
        return r.ok();
    }

    void write_carry(Writer &w, const WindowLoopCarry &c, std::uint32_t version)
    {
        w.matrix(c.bias.mean);
        w.matrix(c.bias.covariance);
        w.matrix(c.acc_gravity);
        w.matrix(c.acc_offset_cov);
        w.value(c.acc_distance);
        w.list(c.points_global, [&](const Point3Di &p) { write_point(w, p); });
        // the second count is the retired turn-window count, kept as 0 so the format does not change
        for (int v : {c.stationary_windows, 0, c.map_rebuilds, c.acc_term_windows, c.rest_windows})
            w.value(v);
        w.value(c.velocity_valid);
        w.matrix(c.velocity_mean);
        w.matrix(c.velocity_cov);
        w.value(c.velocity_time_s);
        w.value(c.first_window_at_rest);
        // format 2 on: the retired cross block cov(end velocity, offset) of honest-inertial-carry layer 2 (removed
        // 2026-11-25), kept as zeros so the format does not change
        const Eigen::Matrix3d retired_velocity_offset_cov = Eigen::Matrix3d::Zero();
        if (version >= 2)
            w.matrix(retired_velocity_offset_cov);
    }

    bool read_carry(Reader &r, WindowLoopCarry &c, std::uint32_t version)
    {
        r.matrix(c.bias.mean);
        r.matrix(c.bias.covariance);
        r.matrix(c.acc_gravity);
        r.matrix(c.acc_offset_cov);
        r.value(c.acc_distance);
        if (!r.list(c.points_global, [&](Point3Di &p) { read_point(r, p); }))
            return false;
        int retired_turn_windows = 0;
        for (int *v : {&c.stationary_windows, &retired_turn_windows, &c.map_rebuilds, &c.acc_term_windows, &c.rest_windows})
            r.value(*v);
        r.value(c.velocity_valid);
        r.matrix(c.velocity_mean);
        r.matrix(c.velocity_cov);
        r.value(c.velocity_time_s);
        r.value(c.first_window_at_rest);
        Eigen::Matrix3d retired_velocity_offset_cov; // format 2 on: the retired cross block, read and dropped
        if (version >= 2)
            r.matrix(retired_velocity_offset_cov);
        return r.ok();
    }
} // namespace

std::vector<std::string> window_capture_differences(const WindowCapture &a, const WindowCapture &b)
{
    // each part serialized as the file holds it, so "equal" means bit for bit
    const auto bytes = [](const std::function<void(Writer &)> &part)
    {
        std::ostringstream s(std::ios::binary);
        Writer w(s);
        part(w);
        return s.str();
    };
    std::vector<std::string> differ;
    const auto check = [&](const std::string &name, const std::function<void(Writer &, const WindowCapture &)> &part)
    {
        if (bytes([&](Writer &w) { part(w, a); }) != bytes([&](Writer &w) { part(w, b); }))
            differ.push_back(name);
    };
    check("range", [](Writer &w, const WindowCapture &c)
          {
              for (std::uint64_t v : {std::uint64_t(c.n_windows), std::uint64_t(c.first), std::uint64_t(c.last), std::uint64_t(c.windows_begin)})
                  w.value(v);
          });
    check("first window", [](Writer &w, const WindowCapture &c) { write_full_window(w, c.first_window); });
    const std::size_t n = std::max(a.windows.size(), b.windows.size());
    for (std::size_t k = 0; k < n; k++)
        check("window " + std::to_string(std::max(a.windows_begin, b.windows_begin) + k + 1), [k](Writer &w, const WindowCapture &c)
              {
                  if (k < c.windows.size())
                      write_full_window(w, c.windows[k]);
              });
    // a point list that differs is named down to its first point and the fields that differ there
    const auto point_detail = [](const std::vector<Point3Di> &x, const std::vector<Point3Di> &y) -> std::string
    {
        if (x.size() != y.size())
            return " (" + std::to_string(x.size()) + " against " + std::to_string(y.size()) + " points)";
        std::size_t count = 0, first = x.size();
        std::string fields;
        for (std::size_t j = 0; j < x.size(); j++)
        {
            std::string f;
            if (x[j].point != y[j].point)
                f += " point";
            if (std::memcmp(&x[j].timestamp, &y[j].timestamp, sizeof(double)) != 0)
                f += " timestamp";
            if (std::memcmp(&x[j].intensity, &y[j].intensity, sizeof(float)) != 0)
                f += " intensity";
            if (x[j].index_pose != y[j].index_pose)
                f += " index_pose";
            if (x[j].lidarid != y[j].lidarid)
                f += " lidarid(" + std::to_string(int(x[j].lidarid)) + "/" + std::to_string(int(y[j].lidarid)) + ")";
            if (x[j].index_point != y[j].index_point)
                f += " index_point";
            if (f.empty())
                continue;
            count++;
            if (first == x.size())
            {
                first = j;
                fields = f;
            }
        }
        return count ? " (" + std::to_string(count) + " of " + std::to_string(x.size()) + " points, the first at " + std::to_string(first) + ":" +
                           fields + ")"
                     : std::string();
    };
    check("points", [](Writer &w, const WindowCapture &c)
          { w.list(c.points, [&](const std::vector<Point3Di> &points) { w.list(points, [&](const Point3Di &p) { write_point(w, p); }); }); });
    if (!differ.empty() && differ.back() == "points")
        for (std::size_t k = 0; k < std::min(a.points.size(), b.points.size()); k++)
        {
            const std::string d = point_detail(a.points[k], b.points[k]);
            if (!d.empty())
            {
                differ.back() += " (window " + std::to_string(a.first + k + 1) + d + ")";
                break;
            }
        }
    check("state (m_g, distances)", [](Writer &w, const WindowCapture &c)
          {
              w.matrix(c.state.m_g.matrix());
              w.value(c.state.consecutive_distance);
              w.value(c.state.total_length_of_calculated_trajectory);
          });
    check("reference points", [](Writer &w, const WindowCapture &c) { w.list(c.state.reference_points, [&](const Point3Di &p) { write_point(w, p); }); });
    // the maps cell by cell in the order of their keys: a hash map's own order depends on its history (no number reads it)
    const auto sorted_buckets = [](Writer &w, const NDTBucketMapType &buckets)
    {
        std::vector<std::uint64_t> keys;
        for (const auto &kv : buckets)
            keys.push_back(kv.first);
        std::sort(keys.begin(), keys.end());
        NDTBucketMapType one;
        w.value(static_cast<std::uint64_t>(keys.size()));
        for (std::uint64_t key : keys)
        {
            one.clear();
            one.emplace(key, buckets.at(key));
            write_buckets(w, one);
        }
    };
    check("NDT map indoor", [&](Writer &w, const WindowCapture &c) { sorted_buckets(w, c.state.buckets_indoor); });
    check("NDT map outdoor", [&](Writer &w, const WindowCapture &c) { sorted_buckets(w, c.state.buckets_outdoor); });
    check("carry (without the map points)", [](Writer &w, const WindowCapture &c)
          {
              WindowLoopCarry carry = c.carry;
              carry.points_global.clear();
              write_carry(w, carry, FORMAT_VERSION);
          });
    check("carry's map points", [](Writer &w, const WindowCapture &c) { w.list(c.carry.points_global, [&](const Point3Di &p) { write_point(w, p); }); });
    if (!differ.empty() && differ.back() == "carry's map points")
        differ.back() += point_detail(a.carry.points_global, b.carry.points_global);
    check("outcomes", [](Writer &w, const WindowCapture &c)
          {
              w.list(c.outcomes, [&](const WindowOutcome &o)
                     {
                         w.value(o.last_iteration);
                         w.list(o.poses, [&](const Eigen::Affine3d &p) { w.matrix(p.matrix()); });
                     });
          });
    return differ;
}

bool write_window_capture(const std::filesystem::path &file, const WindowCapture &capture, const OdometryConfig &config, std::string &why,
                          std::uint32_t format_version)
{
    const std::uint32_t version = format_version == 0 ? FORMAT_VERSION : format_version;
    std::error_code ec;
    if (file.has_parent_path())
        std::filesystem::create_directories(file.parent_path(), ec);
    std::ofstream out(file, std::ios::binary | std::ios::trunc);
    if (!out)
    {
        why = "cannot open '" + file.string() + "' for writing";
        return false;
    }
    Writer w(out);
    out.write(MAGIC, sizeof(MAGIC));
    w.value(version);
    w.value(odometry_settings_hash(config));
    for (std::uint64_t v : {std::uint64_t(capture.n_windows), std::uint64_t(capture.first), std::uint64_t(capture.last),
                            std::uint64_t(capture.windows_begin)})
        w.value(v);
    write_full_window(w, capture.first_window);
    w.list(capture.windows, [&](const Window &win) { write_full_window(w, win); });
    w.list(capture.points, [&](const std::vector<Point3Di> &points) { w.list(points, [&](const Point3Di &p) { write_point(w, p); }); });
    w.matrix(capture.state.m_g.matrix());
    w.value(capture.state.consecutive_distance);
    w.value(capture.state.total_length_of_calculated_trajectory);
    w.list(capture.state.reference_points, [&](const Point3Di &p) { write_point(w, p); });
    write_buckets(w, capture.state.buckets_indoor);
    write_buckets(w, capture.state.buckets_outdoor);
    write_carry(w, capture.carry, version);
    w.list(capture.outcomes, [&](const WindowOutcome &o)
           {
               w.value(o.last_iteration);
               w.list(o.poses, [&](const Eigen::Affine3d &p) { w.matrix(p.matrix()); });
           });
    if (version >= 3)
        w.value(static_cast<std::uint8_t>(config.gyro_bias_from_rests ? 1 : 0));
    out.flush();
    if (!out)
    {
        why = "writing '" + file.string() + "' failed";
        return false;
    }
    return true;
}

bool read_window_capture(const std::filesystem::path &file, WindowCapture &capture, std::uint64_t &settings_hash, std::string &why)
{
    std::ifstream in(file, std::ios::binary);
    if (!in)
    {
        why = "cannot open '" + file.string() + "'";
        return false;
    }
    Reader r(in);
    char magic[sizeof(MAGIC)] = {};
    in.read(magic, sizeof(magic));
    std::uint32_t version = 0;
    r.value(version);
    if (!in || std::memcmp(magic, MAGIC, sizeof(MAGIC)) != 0 || version < OLDEST_READ_VERSION || version > FORMAT_VERSION)
    {
        why = "'" + file.string() + "' is not a window capture of format " + std::to_string(OLDEST_READ_VERSION) + " to " + std::to_string(FORMAT_VERSION);
        return false;
    }
    WindowCapture c;
    r.value(settings_hash);
    std::uint64_t n_windows = 0, first = 0, last = 0, windows_begin = 0;
    r.value(n_windows);
    r.value(first);
    r.value(last);
    r.value(windows_begin);
    c.n_windows = n_windows;
    c.first = first;
    c.last = last;
    c.windows_begin = windows_begin;
    const auto damaged = [&](const char *part)
    {
        why = "'" + file.string() + "' is damaged (" + part + ")";
        return false;
    };
    if (!r.ok() || first > last || last >= n_windows || windows_begin > first)
        return damaged("range");
    if (!read_full_window(r, c.first_window))
        return damaged("first window");
    bool ok = true;
    if (!r.list(c.windows, [&](Window &win) { ok = read_full_window(r, win) && ok; }, 1000000ULL) || !ok ||
        c.windows.size() != std::min(last + 1, n_windows - 1) - windows_begin + 1)
        return damaged("windows");
    if (!r.list(c.points, [&](std::vector<Point3Di> &points) { ok = r.list(points, [&](Point3Di &p) { read_point(r, p); }) && ok; }, 1000000ULL) ||
        !ok || c.points.size() != last - first + 1)
        return damaged("points");
    r.matrix(c.state.m_g.matrix());
    r.value(c.state.consecutive_distance);
    r.value(c.state.total_length_of_calculated_trajectory);
    if (!r.list(c.state.reference_points, [&](Point3Di &p) { read_point(r, p); }) || !read_buckets(r, c.state.buckets_indoor) ||
        !read_buckets(r, c.state.buckets_outdoor))
        return damaged("map");
    if (!read_carry(r, c.carry, version))
        return damaged("loop state");
    if (!r.list(c.outcomes, [&](WindowOutcome &o)
                {
                    r.value(o.last_iteration);
                    ok = r.list(o.poses, [&](Eigen::Affine3d &p) { r.matrix(p.matrix()); }) && ok;
                }, 1000000ULL) || !ok)
        return damaged("outcomes");
    if (version >= 3)
    {
        std::uint8_t rests = 0;
        r.value(rests);
        if (!r.ok() || rests > 1)
            return damaged("rests flag");
        c.gyro_bias_from_rests = rests == 1;
        c.rests_flag_in_file = true;
    }
    capture = std::move(c);
    return true;
}

std::filesystem::path FolderWindowCaptureSink::file() const
{
    std::ostringstream name;
    name << "window_capture_" << std::fixed << std::setprecision(1) << config_.capture_windows_from_s << "-" << config_.capture_windows_to_s
         << "s.bin";
    return folder_ / name.str();
}

bool FolderWindowCaptureSink::write(const WindowCapture &capture, std::string &why)
{
    return write_window_capture(file(), capture, config_, why);
}

bool capture_took_gyro_bias_from_rests(const WindowCapture &capture, std::uint64_t capture_hash, const OdometryConfig &config, bool &known)
{
    known = true;
    if (capture.rests_flag_in_file)
        return capture.gyro_bias_from_rests;
    OdometryConfig with = config, without = config;
    with.gyro_bias_from_rests = true;
    without.gyro_bias_from_rests = false;
    if (capture_hash == odometry_settings_hash(with))
        return true;
    if (capture_hash == odometry_settings_hash(without))
        return false;
    known = false;
    return false;
}

std::string capture_replay_refusal(const WindowCapture &capture, std::uint64_t hash, const OdometryConfig &config)
{
    if (config.use_ground_pattern)
        return "replay: use_ground_pattern is on, and a window capture does not hold the floor of the windows before its range: "
               "use --replay-from with the run's record";
    if (config.use_surface_pattern)
        return "replay: use_surface_pattern is on, and a window capture does not hold the points of the windows before its range: "
               "use --replay-from with the run's record";
    if (config.use_place_after_lost_hold)
        return "replay: use_place_after_lost_hold is on, and a window capture does not hold what was seen before its range: "
               "use --replay-from with the run's record";
    bool rests_known = false;
    const bool capture_rests = capture_took_gyro_bias_from_rests(capture, hash, config, rests_known);
    if (rests_known ? config.gyro_bias_from_rests == capture_rests : !config.gyro_bias_from_rests)
        return "";
    const std::string made = !rests_known     ? "is of an older format that does not say whether it was on"
                             : capture_rests ? "was made with it on"
                                             : "was made with it off";
    return std::string("replay: gyro_bias_from_rests is ") + (config.gyro_bias_from_rests ? "on" : "off") +
           " in the given parameters, and the capture " + made +
           ": a window capture is replayed with its own IMU values, so the setting cannot be changed in a replay (a full run is needed)";
}
