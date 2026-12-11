#include "node_facts.h"

#include <cmath>
#include <cstdio>
#include <optional>

namespace
{
    const char *const not_measured = "not measured";

    std::string number(const std::optional<double> &value, const char *format)
    {
        if (!value)
            return not_measured;
        char text[48];
        snprintf(text, sizeof(text), format, *value);
        return text;
    }

    std::string flags(const std::optional<WindowVerdict> &verdict)
    {
        if (!verdict)
            return not_measured;
        std::string text;
        const auto add = [&](Check check, const char *name) {
            if (check == Check::trigger)
                text += (text.empty() ? "" : ", ") + std::string(name);
        };
        if (verdict->bent_severely == Check::trigger)
            add(verdict->bent_severely, "bent severely");
        else
            add(verdict->bent, "bent");
        add(verdict->fast, "fast");
        add(verdict->bias_high, "gyro bias high");
        return text.empty() ? "none" : text;
    }

    const char *held(LidarHold lidar)
    {
        switch (lidar)
        {
        case LidarHold::Held: return "yes";
        case LidarHold::NotHeld: return "no";
        case LidarHold::AtRest: return "at rest";
        case LidarHold::NotMeasured: break;
        }
        return not_measured;
    }
}

NodeFacts node_facts(const Session &session, const TrajectoryNode &node)
{
    const SessionWindow window = session.window(node.window);
    const WindowEvidence e = window.verdict ? window.verdict->evidence : WindowEvidence();
    const long tenths = std::lround(std::fmax(node.time_s, 0.0f) * 10.0f);
    char time[48];
    snprintf(time, sizeof(time), "%ld:%02ld.%ld", tenths / 600, tenths / 10 % 60, tenths % 10);

    NodeFacts facts;
    facts.window = "Window " + std::to_string(node.window + 1);
    facts.time = time;
    facts.readings = {{"Flags", flags(window.verdict)},
                      {"LiDAR held the travel", held(window.lidar)},
                      {"Information ratio", number(e.information_ratio, "%.3f")},
                      {"Heading bend", number(e.heading_bend_deg, "%.2f deg")},
                      {"Speed", number(e.speed_mps, "%.2f m/s")},
                      {"Gyro bias", number(e.max_bias_deg_s, "%.2f deg/s")},
                      {"Velocity chi2", number(e.velocity_chi2, "%.1f")}};
    return facts;
}
