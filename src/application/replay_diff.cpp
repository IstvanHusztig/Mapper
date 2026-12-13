#include "replay_diff.h"
#include "term_queries.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <ostream>
#include <sstream>
#include <stdexcept>
#include <map>

namespace
{
    constexpr double kPi = 3.14159265358979323846;

    double heading_deg(const Eigen::Affine3d &p)
    {
        return std::atan2(p.linear()(1, 0), p.linear()(0, 0)) * 180.0 / kPi;
    }
    double wrap_deg(double a)
    {
        while (a > 180.0)
            a -= 360.0;
        while (a < -180.0)
            a += 360.0;
        return a;
    }
}

ReplayDiff diff_replays(const std::vector<ReplayWindowPoses> &base, const std::vector<ReplayWindowPoses> &changed,
                        const std::vector<ProbeRow> &base_rows, const std::vector<ProbeRow> &changed_rows, const std::string &motion)
{
    ReplayDiff d;
    d.motion = motion;
    if (base.size() != changed.size())
    {
        d.refused = "the two replays hold " + std::to_string(base.size()) + " and " + std::to_string(changed.size()) + " windows";
        return d;
    }
    for (std::size_t k = 0; k < base.size(); k++)
    {
        const ReplayWindowPoses &a = base[k], &b = changed[k];
        if (a.window != b.window || a.times != b.times || a.poses.size() != b.poses.size() || a.poses.empty())
        {
            d.refused = "window " + std::to_string(a.window) + ": not the same window of the same capture (numbers, node times or node counts differ)";
            return d;
        }
        ReplayWindowDiff w;
        w.window = a.window;
        w.undetermined = a.undetermined || b.undetermined;
        for (std::size_t n = 0; n < a.poses.size(); n++)
            w.identical = w.identical && a.poses[n].matrix() == b.poses[n].matrix();
        const Eigen::Affine3d &a0 = a.poses.front(), &a1 = a.poses.back(), &b0 = b.poses.front(), &b1 = b.poses.back();
        w.start_m = (b0.translation() - a0.translation()).norm();
        w.handoff_m = (b1.translation() - a1.translation()).norm();
        w.own_move_m = ((b1.translation() - b0.translation()) - (a1.translation() - a0.translation())).norm();
        w.start_heading_deg = std::abs(wrap_deg(heading_deg(b0) - heading_deg(a0)));
        w.handoff_heading_deg = std::abs(wrap_deg(heading_deg(b1) - heading_deg(a1)));
        w.own_turn_deg = std::abs(wrap_deg((heading_deg(b1) - heading_deg(b0)) - (heading_deg(a1) - heading_deg(a0))));
        if (!w.identical && !d.first_different)
            d.first_different = w.window;
        d.windows.push_back(w);
    }
    if (!d.first_different)
        return d;

    // the sources, from the first different window on: the result state, the motion asked, per unknown
    TermFilter f;
    f.windows = std::make_pair(*d.first_different, base.back().window);
    f.state = "result";
    f.motion = motion;
    const std::vector<TermMoment> ma = term_moments(base_rows, f), mb = term_moments(changed_rows, f);
    std::map<std::pair<int, std::string>, const TermMoment *> by_key;
    for (const TermMoment &m : ma)
        if (m.window)
            by_key[{*m.window, m.unknown}] = &m;
    for (const TermMoment &m : mb)
    {
        if (!m.window)
            continue;
        const auto it = by_key.find({*m.window, m.unknown});
        if (it == by_key.end())
            continue;
        const TermMoment &a = *it->second;
        if (!term_directions_agree(a, m).comparable)
        {
            if (d.not_comparable.empty() || d.not_comparable.back() != *m.window)
                d.not_comparable.push_back(*m.window);
            continue;
        }
        for (const SourceReading &sb : m.sources)
            for (const SourceReading &sa : a.sources)
                if (sa.source == sb.source)
                    d.sources.push_back({*m.window, m.unknown, sb.source, sa.stiffness, sb.stiffness, sa.contribution, sb.contribution});
    }
    return d;
}

std::string replay_diff_usage()
{
    return "usage: dMapper --probe diff <base window_poses.csv> <changed window_poses.csv> [--motion shift|stretch|curve|turn] [--top n] [--csv]\n";
}

namespace
{
    std::string num(double v, int digits)
    {
        std::ostringstream o;
        o << std::fixed << std::setprecision(digits) << v;
        return o.str();
    }
    std::string opt(const std::optional<double> &v)
    {
        return v ? num(*v, 3) : std::string("-");
    }
}

int run_replay_diff_command(const std::vector<std::string> &args, const ReplayLoader &load, std::ostream &out, std::ostream &err)
{
    std::vector<std::string> files;
    std::string motion = "stretch";
    int top = 10;
    bool csv = false;
    const auto usage = [&](const std::string &why)
    {
        err << "dMapper --probe diff: " << why << "\n" << replay_diff_usage();
        return 2;
    };
    for (std::size_t k = 1; k < args.size(); k++)
    {
        const std::string &a = args[k];
        if (a == "--csv")
            csv = true;
        else if (a == "--motion" || a == "--top")
        {
            if (k + 1 >= args.size())
                return usage(a + " needs a value");
            const std::string &v = args[++k];
            if (a == "--motion")
            {
                if (v != "shift" && v != "stretch" && v != "curve" && v != "turn")
                    return usage("--motion: shift, stretch, curve or turn, not '" + v + "'");
                motion = v;
            }
            else
            {
                try
                {
                    std::size_t used = 0;
                    top = std::stoi(v, &used);
                    if (used != v.size() || top < 1)
                        throw std::invalid_argument("");
                }
                catch (const std::exception &)
                {
                    return usage("--top needs a whole number of at least 1");
                }
            }
        }
        else if (!a.empty() && a[0] == '-')
            return usage("unknown option '" + a + "'");
        else
            files.push_back(a);
    }
    if (files.size() != 2)
        return usage("a base and a changed replay's window_poses.csv are needed");
    std::vector<ReplayWindowPoses> base, changed;
    std::vector<ProbeRow> base_rows, changed_rows;
    std::string why;
    if (!load(files[0], base, base_rows, why) || !load(files[1], changed, changed_rows, why))
    {
        err << "dMapper --probe diff: " << why << "\n";
        return 1;
    }
    const ReplayDiff d = diff_replays(base, changed, base_rows, changed_rows, motion);
    if (!d.refused.empty())
    {
        err << "dMapper --probe diff: " << d.refused << "\n";
        return 1;
    }
    // the windows with the largest hand-off move first (after the first different window), and the sources whose
    // contribution changed most
    std::vector<ReplayWindowDiff> moved;
    for (const ReplayWindowDiff &w : d.windows)
        if (!w.identical)
            moved.push_back(w);
    std::stable_sort(moved.begin(), moved.end(), [](const auto &a, const auto &b) { return a.handoff_m > b.handoff_m; });
    std::vector<ReplaySourceChange> sources = d.sources;
    std::stable_sort(sources.begin(), sources.end(), [](const auto &a, const auto &b)
                     { return std::abs(a.contribution_changed - a.contribution_base) > std::abs(b.contribution_changed - b.contribution_base); });
    if (csv)
    {
        out << "part,window,item,base,changed,value\n";
        out << "first,," << "first_different_window,,," << (d.first_different ? std::to_string(*d.first_different) : std::string("none")) << "\n";
        for (const ReplayWindowDiff &w : d.windows)
        {
            out << "window," << w.window << ",identical,,," << (w.identical ? 1 : 0) << "\n";
            out << "window," << w.window << ",undetermined,,," << (w.undetermined ? 1 : 0) << "\n";
            for (const auto &[item, v] : {std::pair<const char *, double>{"start_m", w.start_m}, {"handoff_m", w.handoff_m}, {"own_move_m", w.own_move_m},
                                          {"start_heading_deg", w.start_heading_deg}, {"handoff_heading_deg", w.handoff_heading_deg},
                                          {"own_turn_deg", w.own_turn_deg}})
                out << "window," << w.window << "," << item << ",,," << std::setprecision(17) << v << "\n";
        }
        for (const ReplaySourceChange &c : d.sources)
        {
            out << "source," << c.window << "," << c.unknown << ":" << c.source << ":stiffness," << opt(c.stiffness_base) << "," << opt(c.stiffness_changed) << ",\n";
            out << "source," << c.window << "," << c.unknown << ":" << c.source << ":contribution," << std::setprecision(17) << c.contribution_base << ","
                << c.contribution_changed << ",\n";
        }
        return 0;
    }
    out << "diff of two replays (" << d.windows.size() << " windows; " << files[0] << " -> " << files[1] << ")\n";
    if (!d.first_different)
    {
        out << "identical: every window's poses equal bit for bit\n";
        return 0;
    }
    out << "first window that differs: " << *d.first_different << "\n";
    out << "\nwindows that moved, largest hand-off first (start = what came in; hand-off = the last node; own = the window's response,\n"
           "the change of its own move from first to last node)\n";
    out << "  window   start m   hand-off m   own move m   start deg   hand-off deg   own turn deg\n";
    for (std::size_t k = 0; k < moved.size() && k < static_cast<std::size_t>(top); k++)
    {
        const ReplayWindowDiff &w = moved[k];
        if (w.undetermined)
        {
            out << "  w" << std::left << std::setw(6) << w.window << std::right << "  undetermined (a solve failed under the change)\n";
            continue;
        }
        out << "  w" << std::left << std::setw(6) << w.window << std::right << std::setw(9) << num(w.start_m, 4) << std::setw(13) << num(w.handoff_m, 4)
            << std::setw(13) << num(w.own_move_m, 4) << std::setw(12) << num(w.start_heading_deg, 3) << std::setw(15) << num(w.handoff_heading_deg, 3)
            << std::setw(15) << num(w.own_turn_deg, 3) << "\n";
    }
    if (moved.size() > static_cast<std::size_t>(top))
        out << "  ... " << moved.size() - top << " more (--top)\n";
    out << "\nsources whose contribution changed most (result state, motion " << d.motion << "; stiffness = share of what holds,\n"
           "contribution = what pushes, m or deg)\n";
    if (base_rows.empty() || changed_rows.empty())
        out << "  NOT MEASURED: no per-term rows beside " << (base_rows.empty() ? files[0] : files[1]) << " (log_window_terms was off)\n";
    else
    {
        out << "  window  unknown  source                 stiffness base -> changed   contribution base -> changed\n";
        for (std::size_t k = 0; k < sources.size() && k < static_cast<std::size_t>(top); k++)
        {
            const ReplaySourceChange &c = sources[k];
            out << "  w" << std::left << std::setw(6) << c.window << std::setw(9) << c.unknown << std::setw(23) << c.source << std::right << std::setw(8)
                << opt(c.stiffness_base) << " -> " << std::left << std::setw(14) << opt(c.stiffness_changed) << std::right << std::setw(10)
                << num(c.contribution_base, 5) << " -> " << num(c.contribution_changed, 5) << "\n";
        }
        if (!d.not_comparable.empty())
        {
            out << "  not compared (travel directions differ by more than 10 degrees or one is a fallback): windows";
            for (int w : d.not_comparable)
                out << " " << w;
            out << "\n";
        }
    }
    out << "\nA move is read against the section's spread under meaningless changes (Stress), which this diff does not supply.\n";
    return 0;
}
