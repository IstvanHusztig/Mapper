#include "replay_diff.h"
#include "term_queries.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <map>
#include <ostream>
#include <set>
#include <sstream>
#include <stdexcept>

namespace
{
    constexpr double kPi = 3.14159265358979323846;

    // the turn about the world vertical from orientation a to orientation b: the z part of the rotation vector of
    // b a^T, as the window verdict reads a heading bend (well defined however the sensor is mounted)
    double yaw_change_deg(const Eigen::Matrix3d &a, const Eigen::Matrix3d &b)
    {
        const Eigen::AngleAxisd aa(b * a.transpose());
        return aa.angle() * aa.axis().z() * 180.0 / kPi;
    }

    // the change of a run's rows (all rows of one replay carry one run name)
    std::string change_of_rows(const std::vector<ProbeRow> &rows)
    {
        for (const ProbeRow &r : rows)
            if (!r.run.empty())
                return replay_change_of_run(r.run);
        return "";
    }

    // per (window, unknown) the moment of the rows
    std::map<std::pair<int, std::string>, TermMoment> moments_by_key(const std::vector<ProbeRow> &rows, const TermFilter &f)
    {
        std::map<std::pair<int, std::string>, TermMoment> out;
        for (TermMoment &m : term_moments(rows, f))
            if (m.window)
                out[{*m.window, m.unknown}] = std::move(m);
        return out;
    }

    const SourceReading *find_source(const TermMoment &m, const std::string &source)
    {
        for (const SourceReading &s : m.sources)
            if (s.source == source)
                return &s;
        return nullptr;
    }

    bool same_value(const std::optional<double> &a, const std::optional<double> &b, double tolerance)
    {
        if (a.has_value() != b.has_value())
            return false;
        return !a || std::abs(*a - *b) <= tolerance * std::max({1.0, std::abs(*a), std::abs(*b)});
    }
}

std::string replay_change_of_run(const std::string &run)
{
    const auto slash = run.find_last_of('/');
    const std::string last = slash == std::string::npos ? run : run.substr(slash + 1);
    if (last == "clock-free" || last.rfind("set:", 0) == 0 || last.rfind("scale:", 0) == 0)
        return last;
    return "";
}

ReplayDiff diff_replays(const std::vector<ReplayWindowPoses> &base, const std::vector<ReplayWindowPoses> &changed,
                        const std::vector<ProbeRow> &base_rows, const std::vector<ProbeRow> &changed_rows, const std::string &motion)
{
    ReplayDiff d;
    d.motion = motion;
    d.base_change = change_of_rows(base_rows);
    d.change = change_of_rows(changed_rows);
    if (d.change.rfind("scale:", 0) == 0)
    {
        const std::string rest = d.change.substr(6);
        const auto eq = rest.find('=');
        if (eq != std::string::npos)
        {
            d.scale_source = rest.substr(0, eq);
            try
            {
                d.scale_k = std::stod(rest.substr(eq + 1));
            }
            catch (const std::exception &)
            {
            }
        }
    }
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
        const Eigen::Vector3d handoff = b1.translation() - a1.translation();
        w.handoff_m = handoff.norm();
        w.own_move_m = ((b1.translation() - b0.translation()) - (a1.translation() - a0.translation())).norm();
        w.start_heading_deg = std::abs(yaw_change_deg(a0.linear(), b0.linear()));
        w.handoff_heading_deg = std::abs(yaw_change_deg(a1.linear(), b1.linear()));
        w.own_turn_deg = std::abs(yaw_change_deg(a0.linear(), a1.linear()) - yaw_change_deg(b0.linear(), b1.linear()));
        // along / sideways / up of the base window's horizontal travel
        const Eigen::Vector2d travel = (a1.translation() - a0.translation()).head<2>();
        if (travel.norm() >= 0.01)
        {
            const Eigen::Vector2d u = travel.normalized();
            w.handoff_axes_m = Eigen::Vector3d(handoff.x() * u.x() + handoff.y() * u.y(), -handoff.x() * u.y() + handoff.y() * u.x(), handoff.z());
        }
        // the velocities the two replays' features recorded
        const ReplayWindowVelocity &va = a.velocity, &vb = b.velocity;
        if (va.prior && vb.prior)
            w.prior_change_mps = (*vb.prior - *va.prior).norm();
        if (va.prior_sigma)
            w.prior_sigma_base_mps = va.prior_sigma->norm();
        if (vb.prior_sigma)
            w.prior_sigma_changed_mps = vb.prior_sigma->norm();
        if (va.handed_sigma)
            w.handed_sigma_base_mps = va.handed_sigma->norm();
        if (vb.handed_sigma)
            w.handed_sigma_changed_mps = vb.handed_sigma->norm();
        w.velocity_left_open = w.handed_sigma_base_mps && w.handed_sigma_changed_mps && *w.handed_sigma_base_mps > 0.0 &&
                               *w.handed_sigma_changed_mps >= kHandedSigmaBlowup * *w.handed_sigma_base_mps;
        if (!w.identical && !d.first_different)
            d.first_different = w.window;
        d.windows.push_back(w);
    }
    if (!d.first_different)
        return d;

    // the rows from the first different window on: the result state, the motion asked, per unknown
    TermFilter f;
    f.windows = std::make_pair(*d.first_different, base.back().window);
    f.state = "result";
    f.motion = motion;
    const auto ma = moments_by_key(base_rows, f), mb = moments_by_key(changed_rows, f);

    // the scaled source's weight ratio, per window and unknown (directions need not agree: the weight is the source's)
    if (!d.scale_source.empty())
        for (const auto &[key, a] : ma)
        {
            const auto it = mb.find(key);
            if (it == mb.end())
                continue;
            const SourceReading *sa = find_source(a, d.scale_source), *sb = find_source(it->second, d.scale_source);
            if (!sa || !sb)
                continue;
            ReplayScaleRatio r{key.first, key.second, std::nullopt};
            if (sa->weight && sb->weight && *sa->weight != 0.0)
                r.ratio = *sb->weight / *sa->weight;
            d.scale_ratios.push_back(r);
        }

    for (const auto &[key, a] : ma)
    {
        const auto it = mb.find(key);
        if (it == mb.end())
            continue;
        const TermMoment &m = it->second;
        if (!term_directions_agree(a, m).comparable)
        {
            if (d.not_comparable.empty() || d.not_comparable.back() != key.first)
                d.not_comparable.push_back(key.first);
            continue;
        }
        // every source of either replay: one the change switched on or off is often the most telling row
        std::vector<std::string> names;
        for (const SourceReading &s : a.sources)
            names.push_back(s.source);
        for (const SourceReading &s : m.sources)
            if (std::find(names.begin(), names.end(), s.source) == names.end())
                names.push_back(s.source);
        for (const std::string &name : names)
        {
            const SourceReading *sa = find_source(a, name), *sb = find_source(m, name);
            ReplaySourceChange c{key.first, key.second, name};
            if (sa)
            {
                c.weight_base = sa->weight;
                c.stiffness_base = sa->stiffness;
                c.contribution_base = sa->contribution;
            }
            if (sb)
            {
                c.weight_changed = sb->weight;
                c.stiffness_changed = sb->stiffness;
                c.contribution_changed = sb->contribution;
            }
            c.presence = !sa ? "changed only" : !sb ? "base only" : "";
            // a row where nothing moved (weight, share and contribution) says nothing about the change
            if (sa && sb && same_value(c.weight_base, c.weight_changed, 1e-9) && same_value(c.stiffness_base, c.stiffness_changed, 1e-9) &&
                std::abs(c.contribution_changed - c.contribution_base) <= 1e-9)
            {
                d.sources_unchanged++;
                continue;
            }
            d.sources.push_back(c);
        }
    }
    std::sort(d.not_comparable.begin(), d.not_comparable.end());
    d.not_comparable.erase(std::unique(d.not_comparable.begin(), d.not_comparable.end()), d.not_comparable.end());
    return d;
}

std::string replay_diff_usage()
{
    return "usage: dMapper-cmd --probe diff <base window_poses.csv> <changed window_poses.csv> [--motion shift|stretch|curve|turn] [--top n] [--csv]\n";
}

namespace
{
    std::string num(double v, int digits)
    {
        std::ostringstream o;
        o << std::fixed << std::setprecision(digits) << v;
        return o.str();
    }
    std::string opt(const std::optional<double> &v, int digits = 3)
    {
        return v ? num(*v, digits) : std::string("-");
    }
    std::string csv_opt(const std::optional<double> &v)
    {
        if (!v)
            return "";
        std::ostringstream o;
        o << std::setprecision(17) << *v;
        return o.str();
    }
    std::string mm_s(const std::optional<double> &v)
    {
        return v ? num(*v * 1000.0, 1) : std::string("-");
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
    std::vector<ReplayWindowDiff> moved;
    for (const ReplayWindowDiff &w : d.windows)
        if (!w.identical)
            moved.push_back(w);
    std::stable_sort(moved.begin(), moved.end(), [](const auto &a, const auto &b) { return a.handoff_m > b.handoff_m; });
    std::vector<ReplaySourceChange> sources = d.sources;
    // a source the change switched on or off first, then by the change of contribution
    std::stable_sort(sources.begin(), sources.end(), [](const auto &a, const auto &b)
                     {
                         if (a.presence.empty() != b.presence.empty())
                             return !a.presence.empty();
                         return std::abs(a.contribution_changed - a.contribution_base) > std::abs(b.contribution_changed - b.contribution_base);
                     });
    // the scale ratios by window: along, side, up
    std::map<int, std::map<std::string, std::optional<double>>> ratios;
    for (const ReplayScaleRatio &r : d.scale_ratios)
        ratios[r.window][r.unknown] = r.ratio;

    if (csv)
    {
        out << "part,window,item,base,changed,value\n";
        out << "change,,base_change,,," << d.base_change << "\n";
        out << "change,,change,,," << d.change << "\n";
        out << "first,,first_different_window,,," << (d.first_different ? std::to_string(*d.first_different) : std::string("none")) << "\n";
        for (const ReplayWindowDiff &w : d.windows)
        {
            out << "window," << w.window << ",identical,,," << (w.identical ? 1 : 0) << "\n";
            out << "window," << w.window << ",undetermined,,," << (w.undetermined ? 1 : 0) << "\n";
            out << "window," << w.window << ",velocity_left_open,,," << (w.velocity_left_open ? 1 : 0) << "\n";
            for (const auto &[item, v] : {std::pair<const char *, double>{"start_m", w.start_m}, {"handoff_m", w.handoff_m}, {"own_move_m", w.own_move_m},
                                          {"start_heading_deg", w.start_heading_deg}, {"handoff_heading_deg", w.handoff_heading_deg},
                                          {"own_turn_deg", w.own_turn_deg}})
                out << "window," << w.window << "," << item << ",,," << std::setprecision(17) << v << "\n";
            if (w.handoff_axes_m)
                for (int i = 0; i < 3; i++)
                    out << "window," << w.window << ",handoff_" << (i == 0 ? "along" : i == 1 ? "side" : "up") << "_m,,," << std::setprecision(17)
                        << (*w.handoff_axes_m)(i) << "\n";
            out << "window," << w.window << ",velocity_prior_change_mps,,," << csv_opt(w.prior_change_mps) << "\n";
            out << "window," << w.window << ",velocity_prior_sigma_mps," << csv_opt(w.prior_sigma_base_mps) << "," << csv_opt(w.prior_sigma_changed_mps) << ",\n";
            out << "window," << w.window << ",handed_velocity_sigma_mps," << csv_opt(w.handed_sigma_base_mps) << "," << csv_opt(w.handed_sigma_changed_mps) << ",\n";
        }
        for (const ReplayScaleRatio &r : d.scale_ratios)
            out << "scale," << r.window << "," << r.unknown << ":" << d.scale_source << ":weight_ratio,,," << csv_opt(r.ratio) << "\n";
        for (const ReplaySourceChange &c : d.sources)
        {
            const std::string item = c.unknown + ":" + c.source;
            out << "source," << c.window << "," << item << ":weight," << csv_opt(c.weight_base) << "," << csv_opt(c.weight_changed) << ",\n";
            out << "source," << c.window << "," << item << ":stiffness," << csv_opt(c.stiffness_base) << "," << csv_opt(c.stiffness_changed) << ",\n";
            out << "source," << c.window << "," << item << ":contribution," << std::setprecision(17) << c.contribution_base << "," << c.contribution_changed << ",\n";
            if (!c.presence.empty())
                out << "source," << c.window << "," << item << ":presence,,," << c.presence << "\n";
        }
        return 0;
    }

    out << "diff of two replays (" << d.windows.size() << " windows; " << files[0] << " -> " << files[1] << ")\n";
    out << "change: " << (d.change.empty() ? std::string("not recorded (no per-term rows, or not a replay with a change)") : d.change)
        << "; base: " << (d.base_change.empty() ? std::string("not recorded") : d.base_change) << "\n";
    if (!d.change.empty() && d.base_change != "clock-free")
        out << "  note: a change is read against the clock-free base (dMapper-cmd --replay ... --clock-free); this base is "
            << (d.base_change.empty() ? "not known to be one" : d.base_change) << "\n";
    if (!d.first_different)
    {
        out << "identical: every window's poses equal bit for bit\n";
        return 0;
    }
    out << "first window that differs: " << *d.first_different << "\n";

    if (!d.scale_source.empty())
    {
        out << "\nthe change where it acts: " << d.scale_source << "'s weight, changed / base, per window (result state, motion " << d.motion
            << "); asked k = " << (d.scale_k ? num(*d.scale_k, 3) : std::string("?")) << "\n";
        if (ratios.empty())
            out << "  NOT MEASURED: no per-term rows of " << d.scale_source << " in both replays (log_window_terms was off)\n";
        else
        {
            out << "  window    along     side       up\n";
            for (const auto &[w, by] : ratios)
            {
                const auto get = [&](const char *u) { const auto it = by.find(u); return it == by.end() ? std::optional<double>() : it->second; };
                out << "  w" << std::left << std::setw(6) << w << std::right << std::setw(9) << opt(get("along")) << std::setw(9) << opt(get("side"))
                    << std::setw(9) << opt(get("up")) << "\n";
            }
            out << "  A ratio below k: the source's weight depends on what the window before handed on (a carried prior's\n"
                   "  covariance is the solved one of the window before), so the scale compounds along the section.\n";
        }
    }

    out << "\nwindows that moved, largest hand-off first [mm, deg] (start = what came in; hand-off = the last node, also along /\n"
           "sideways / up of the base window's travel; own = the window's response, the change of its own move from first to\n"
           "last node)\n";
    out << "  window  start  hand-off  (along   side     up)   own   start deg  hand-off deg  own turn deg\n";
    for (std::size_t k = 0; k < moved.size() && k < static_cast<std::size_t>(top); k++)
    {
        const ReplayWindowDiff &w = moved[k];
        out << "  w" << std::left << std::setw(6) << w.window << std::right;
        if (w.undetermined)
        {
            out << "  undetermined (no step could be solved under the change)\n";
            continue;
        }
        out << std::setw(6) << num(w.start_m * 1000, 2) << std::setw(10) << num(w.handoff_m * 1000, 2);
        if (w.handoff_axes_m)
            out << "  (" << std::setw(6) << num((*w.handoff_axes_m)(0) * 1000, 2) << std::setw(7) << num((*w.handoff_axes_m)(1) * 1000, 2) << std::setw(7)
                << num((*w.handoff_axes_m)(2) * 1000, 2) << ")";
        else
            out << "  (no travel        )";
        out << std::setw(6) << num(w.own_move_m * 1000, 2) << std::setw(11) << num(w.start_heading_deg, 3) << std::setw(14) << num(w.handoff_heading_deg, 3)
            << std::setw(14) << num(w.own_turn_deg, 3) << "\n";
    }
    if (moved.size() > static_cast<std::size_t>(top))
        out << "  ... " << moved.size() - top << " more (--top)\n";

    // the velocity the windows were given and handed on, in window order
    bool any_velocity = false;
    for (const ReplayWindowDiff &w : d.windows)
        any_velocity = any_velocity || w.prior_sigma_base_mps || w.handed_sigma_base_mps;
    out << "\nthe velocity per window [mm/s] (prior = what the window was given; handed = the sigma it handed on)\n";
    if (!any_velocity)
        out << "  NOT MEASURED: no window_features.csv with the prepared and handed velocity beside the poses\n";
    else
    {
        out << "  window  prior moved   prior sigma base -> changed   handed sigma base -> changed\n";
        for (const ReplayWindowDiff &w : d.windows)
        {
            if (w.window < *d.first_different)
                continue;
            out << "  w" << std::left << std::setw(6) << w.window << std::right << std::setw(11) << mm_s(w.prior_change_mps) << std::setw(15)
                << mm_s(w.prior_sigma_base_mps) << " -> " << std::left << std::setw(11) << mm_s(w.prior_sigma_changed_mps) << std::right << std::setw(12)
                << mm_s(w.handed_sigma_base_mps) << " -> " << mm_s(w.handed_sigma_changed_mps)
                << (w.velocity_left_open ? "   LEFT OPEN: the window no longer fixes its end velocity" : "") << "\n";
        }
    }

    out << "\nsources whose contribution changed most (result state, motion " << d.motion << "; weight = the source's own;\n"
           "stiffness = its share of what holds, which changes when another source's weight changes; contribution = what\n"
           "pushes, m or deg)\n";
    if (base_rows.empty() || changed_rows.empty())
        out << "  NOT MEASURED: no per-term rows beside " << (base_rows.empty() ? files[0] : files[1]) << " (log_window_terms was off)\n";
    else if (sources.empty())
        out << "  no source changed visibly along " << d.motion << " (" << d.sources_unchanged << " rows unchanged)\n";
    else
    {
        out << "  window  unknown  source            weight base -> changed      stiffness base -> changed   contribution base -> changed\n";
        for (std::size_t k = 0; k < sources.size() && k < static_cast<std::size_t>(top); k++)
        {
            const ReplaySourceChange &c = sources[k];
            std::ostringstream wb, wc;
            wb << std::setprecision(4) << (c.weight_base ? *c.weight_base : 0.0);
            wc << std::setprecision(4) << (c.weight_changed ? *c.weight_changed : 0.0);
            out << "  w" << std::left << std::setw(6) << c.window << std::setw(9) << c.unknown << std::setw(17) << c.source << std::right << std::setw(10)
                << (c.weight_base ? wb.str() : std::string("-")) << " -> " << std::left << std::setw(12) << (c.weight_changed ? wc.str() : std::string("-"))
                << std::right << std::setw(8) << opt(c.stiffness_base) << " -> " << std::left << std::setw(14) << opt(c.stiffness_changed) << std::right
                << std::setw(10) << num(c.contribution_base, 5) << " -> " << num(c.contribution_changed, 5)
                << (c.presence.empty() ? std::string() : "   (" + c.presence + ": the change switched it " + (c.presence == "base only" ? "off" : "on") + ")")
                << "\n";
        }
        if (d.sources_unchanged > 0)
            out << "  (" << d.sources_unchanged << " rows where nothing changed are left out)\n";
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
