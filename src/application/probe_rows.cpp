#include "probe_rows.h"

#include <cmath>

const std::array<const char *, 19> &probe_row_columns()
{
    static const std::array<const char *, 19> columns = {"producer", "run",    "settings_hash", "commit", "stage",   "level",    "update",
                                                         "window",   "state",  "iteration",     "t0",     "t1",      "probe",    "source",
                                                         "item",     "unknown", "quantity",     "value",  "unit"};
    return columns;
}

const std::array<const char *, 18> &probe_unknowns()
{
    static const std::array<const char *, 18> unknowns = {"along",    "side",     "up",       "roll",      "pitch",     "yaw",
                                                          "bias_x",   "bias_y",   "bias_z",   "offset_x",  "offset_y",  "offset_z",
                                                          "v_start_x", "v_start_y", "v_start_z", "v_end_x", "v_end_y", "v_end_z"};
    return unknowns;
}

const char *term_unknown_name(int motion, int direction)
{
    static const char *translation[kTermDirections] = {"along", "side", "up"};
    static const char *rotation[kTermDirections] = {"roll", "pitch", "yaw"};
    return motion == 3 ? rotation[direction] : translation[direction];
}

std::vector<ProbeRow> window_direction_rows(const ProbeRunInfo &run, int window, double time_s, double duration_s, double along_x,
                                            double along_y, double horizontal_move_m)
{
    std::vector<ProbeRow> out;
    ProbeRow base;
    base.producer = "odometry";
    base.run = run.run;
    base.settings_hash = run.settings_hash;
    base.commit = run.commit;
    base.stage = "odometry";
    base.window = window;
    base.t0 = time_s;
    base.t1 = std::isfinite(duration_s) && duration_s > 0.0 ? time_s + duration_s : time_s; // the window's span [t0, t1)
    base.probe = "window_direction";
    base.source = "travel";
    base.unit = "1";
    for (const auto &[quantity, value] : {std::pair<const char *, double>{"along_x", along_x}, {"along_y", along_y},
                                          {"fallback", horizontal_move_m < 0.01 ? 1.0 : 0.0}})
    {
        if (!std::isfinite(value))
            return {};
        ProbeRow r = base;
        r.quantity = quantity;
        r.value = value;
        out.push_back(std::move(r));
    }
    return out;
}

std::vector<ProbeRow> window_term_table_rows(const WindowTermTable &table, const ProbeRunInfo &run, int window, const std::string &state,
                                             double time_s)
{
    std::vector<ProbeRow> out;
    ProbeRow base;
    base.producer = "odometry";
    base.run = run.run;
    base.settings_hash = run.settings_hash;
    base.commit = run.commit;
    base.stage = "odometry";
    base.window = window;
    base.state = state;
    base.t0 = base.t1 = time_s;
    base.probe = "window_terms";
    for (const WindowTermRow &r : table.rows)
    {
        base.source = r.name;
        const auto add = [&](const std::string &quantity, double value, const char *unit, const char *unknown = "")
        {
            if (!std::isfinite(value))
                return;
            ProbeRow row = base;
            row.unknown = unknown;
            row.quantity = quantity;
            row.value = value;
            row.unit = unit;
            out.push_back(std::move(row));
        };
        add("in_total", r.in_total ? 1.0 : 0.0, "1");
        add("cost", r.cost, "1");
        add("residuals", double(r.residuals), "residuals");
        for (const char *kind : {"weight", "pull"})
            for (int m = 0; m < kTermMotions; m++)
                for (int d = 0; d < kTermDirections; d++)
                {
                    const bool weight = kind[0] == 'w';
                    const bool turn = m == 3;
                    const char *unit = weight ? (turn ? "1/deg2" : "1/m2") : (turn ? "deg" : "m");
                    add(std::string(kind) + "_" + term_motion_name(m), weight ? r.weight[m][d] : r.pull[m][d], unit, term_unknown_name(m, d));
                }
    }
    return out;
}
