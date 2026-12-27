#include "odometry_snapshot_file.h"
#include "binary_io.h"
#include "setting_rules.h"

#include <cstring>
#include <fstream>
#include <map>
#include <type_traits>
#include <variant>

namespace
{
    constexpr char MAGIC[8] = {'D', 'M', 'S', 'N', 'A', 'P', '0', '1'};
    constexpr std::uint32_t FORMAT_VERSION = 2;          // 2: the windows' readings after the run state
    constexpr std::uint32_t FIRST_READABLE_VERSION = 1; // 1: without readings

    // FNV-1a over raw bytes
    struct Hash
    {
        std::uint64_t h = 1469598103934665603ULL;
        void bytes(const void *data, size_t n)
        {
            const unsigned char *p = static_cast<const unsigned char *>(data);
            for (size_t i = 0; i < n; i++)
            {
                h ^= p[i];
                h *= 1099511628211ULL;
            }
        }
        template <typename T>
        void value(const T &v)
        {
            static_assert(std::is_trivially_copyable_v<T>);
            bytes(&v, sizeof(T));
        }
        void text(const std::string &s)
        {
            value(static_cast<std::uint64_t>(s.size()));
            bytes(s.data(), s.size());
        }
    };

    void hash_grid(Hash &h, const char *name, const NdtGridParameters &g)
    {
        h.text(name);
        for (double v : {g.bounding_box_min_X, g.bounding_box_min_Y, g.bounding_box_min_Z, g.bounding_box_max_X, g.bounding_box_max_Y,
                         g.bounding_box_max_Z, g.bounding_box_extension, g.resolution_X, g.resolution_Y, g.resolution_Z})
            h.value(v);
        for (int v : {g.number_of_buckets_X, g.number_of_buckets_Y, g.number_of_buckets_Z})
            h.value(v);
        h.value(g.number_of_buckets);
    }

    using binary_io::Reader;
    using binary_io::Writer;
    using binary_io::read_window;
    using binary_io::write_window;
} // namespace

void write_window_readings(Writer &w, const std::vector<Window> &windows)
{
    w.list(windows,
           [&](const Window &win)
           {
               w.value(static_cast<std::uint8_t>(win.readings ? 1 : 0));
               if (!win.readings)
                   return;
               const WindowReadings &x = *win.readings;
               w.value(x.information_ratio);
               w.matrix(x.weak_axis);
               w.value(static_cast<std::uint8_t>((x.at_rest ? 1 : 0) + (x.pattern_measured ? 2 : 0) + (x.place_found_again ? 4 : 0)));
               w.matrix(x.placed_move);
               w.value(x.duration_s);
           });
}

bool read_window_readings(Reader &r, std::vector<Window> &windows)
{
    std::uint64_t n = 0;
    r.value(n);
    if (!r.ok() || n != windows.size())
        return false;
    for (Window &win : windows)
    {
        std::uint8_t present = 0;
        r.value(present);
        if (!r.ok() || present > 1)
            return false;
        win.readings.reset();
        if (!present)
            continue;
        WindowReadings x;
        std::uint8_t flags = 0; // 1: at rest, 2: the pattern measured it, 4: the place was found again after it
        r.value(x.information_ratio);
        r.matrix(x.weak_axis);
        r.value(flags);
        r.matrix(x.placed_move);
        r.value(x.duration_s);
        if (!r.ok() || flags > 7)
            return false;
        x.at_rest = (flags & 1) != 0;
        x.pattern_measured = (flags & 2) != 0;
        x.place_found_again = (flags & 4) != 0;
        win.readings = x;
    }
    return true;
}

namespace
{
    // the odometry's settings by name, those of the config itself: the order they are hashed in
    std::map<std::string, const SettingRule *> hashed_settings()
    {
        std::map<std::string, const SettingRule *> out;
        for (const SettingSection &section : setting_sections())
            if (section.stage == SettingStage::odometry)
                for (const SettingRule &rule : section.settings)
                    if (!std::holds_alternative<double TaitBryanPose::*>(rule.member)) // hashed on their own, at the end
                        out.emplace(rule.name, &rule);
        return out;
    }

    // removed settings that were always hashed, by name: still hashed, with the value they always had, so snapshots and
    // captures made before the removal still match
    std::map<std::string, double> hashed_removed_settings()
    {
        std::map<std::string, double> out;
        for (const RemovedSetting &removed : removed_settings())
            if (removed.trace == RemovedSetting::Trace::in_odometry_hash)
                out.emplace(removed.name, *removed.accepted);
        return out;
    }

    // a setting that came later and stands at the value it came with is left out (SettingAdded): snapshots made before it
    // existed still match
    void hash_setting(Hash &h, const SettingRule &rule, const OdometryConfig &config)
    {
        static const OdometryConfig when_added = settings_when_added();
        std::visit(
            [&](auto member)
            {
                if constexpr (requires { config.*member; })
                {
                    const auto &v = config.*member;
                    if (rule.added != SettingAdded::from_the_start && v == when_added.*member)
                        return;
                    h.text(rule.name);
                    if constexpr (std::is_same_v<std::decay_t<decltype(v)>, std::string>)
                        h.text(v);
                    else
                        h.value(v);
                }
            },
            rule.member);
    }
} // namespace

std::uint64_t odometry_settings_hash(const OdometryConfig &config)
{
    static const std::map<std::string, const SettingRule *> settings = hashed_settings();
    static const std::map<std::string, double> removed = hashed_removed_settings();

    Hash h;
    auto next_removed = removed.begin();
    const auto hash_removed = [&]
    {
        h.text(next_removed->first);
        h.value(next_removed->second);
        ++next_removed;
    };
    for (const auto &[name, rule] : settings)
    {
        while (next_removed != removed.end() && next_removed->first < name)
            hash_removed();
        hash_setting(h, *rule, config);
    }
    while (next_removed != removed.end())
        hash_removed();
    hash_grid(h, "in_out_params_indoor", config.in_out_params_indoor);
    hash_grid(h, "in_out_params_outdoor", config.in_out_params_outdoor);
    h.text("motion_model_correction");
    for (double v : {config.motion_model_correction.px, config.motion_model_correction.py, config.motion_model_correction.pz,
                     config.motion_model_correction.om, config.motion_model_correction.fi, config.motion_model_correction.ka})
        h.value(v);
    return h.h;
}

bool write_odometry_snapshot(const std::filesystem::path &file, const OdometrySnapshot &snapshot, const OdometryConfig &config, std::string &why)
{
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
    w.value(FORMAT_VERSION);
    w.value(odometry_settings_hash(config));
    w.list(snapshot.windows, [&](const Window &win) { write_window(w, win); });
    w.matrix(snapshot.m_g.matrix());
    w.value(snapshot.total_length_of_calculated_trajectory);
    w.value(snapshot.consecutive_distance);
    write_window_readings(w, snapshot.windows);
    out.flush();
    if (!out)
    {
        why = "writing '" + file.string() + "' failed";
        return false;
    }
    return true;
}

bool read_odometry_snapshot(const std::filesystem::path &file, const OdometryConfig &config, OdometrySnapshot &snapshot, std::string &why)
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
    if (!in || std::memcmp(magic, MAGIC, sizeof(MAGIC)) != 0 || version < FIRST_READABLE_VERSION || version > FORMAT_VERSION)
    {
        why = "'" + file.string() + "' is not an odometry snapshot of format " + std::to_string(FIRST_READABLE_VERSION) + " to " +
              std::to_string(FORMAT_VERSION);
        return false;
    }
    std::uint64_t hash = 0;
    r.value(hash);
    if (hash != odometry_settings_hash(config))
    {
        why = "the snapshot was made with other odometry settings than the given parameters (only loop closure, consistency, "
              "debug logging and output paths may differ)";
        return false;
    }
    OdometrySnapshot s;
    if (!r.list(s.windows, [&](Window &win) { read_window(r, win); }, 10000000ULL))
    {
        why = "'" + file.string() + "' is damaged (window list)";
        return false;
    }
    r.matrix(s.m_g.matrix());
    r.value(s.total_length_of_calculated_trajectory);
    r.value(s.consecutive_distance);
    if (!r.ok())
    {
        why = "'" + file.string() + "' is damaged (run state)";
        return false;
    }
    if (version >= 2 && !read_window_readings(r, s.windows))
    {
        why = "'" + file.string() + "' is damaged (window readings)";
        return false;
    }
    snapshot = std::move(s);
    return true;
}
