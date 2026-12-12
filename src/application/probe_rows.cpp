#include "probe_rows.h"

#include <cmath>

const std::array<const char *, 19> &probe_row_columns()
{
    static const std::array<const char *, 19> columns = {"producer", "run",    "settings_hash", "commit", "stage",   "level",    "update",
                                                         "window",   "state",  "iteration",     "t0",     "t1",      "probe",    "source",
                                                         "item",     "unknown", "quantity",     "value",  "unit"};
    return columns;
}

const char *term_unknown_name(int motion, int direction)
{
    static const char *translation[kTermDirections] = {"along", "side", "up"};
    static const char *rotation[kTermDirections] = {"roll", "pitch", "yaw"};
    return motion == 3 ? rotation[direction] : translation[direction];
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
