#include "replay_command.h"
#include "window_noise_model.h"

#include <cmath>
#include <limits>
#include <stdexcept>

std::string ReplayCommand::change_name() const
{
    if (!set_key.empty())
        return "set:" + set_key + "=" + set_value;
    if (!scale_source.empty())
        return "scale:" + scale_source + "=" + scale_text;
    return "";
}

std::string replay_usage()
{
    return "usage: dMapper-cmd --replay <window capture> <params.toml> [--clock-free] [--set <key>=<value> | --term-scale <source>=<k>] "
           "[--out <folder>]\n"
           "  --clock-free        the iterations end by the settings' count or by convergence, never by the time limit\n"
           "  --set key=value     one setting changed (only a replayable one; implies --clock-free)\n"
           "  --term-scale s=k    every weight of one source times k >= 0 (implies --clock-free); sources:";
}

namespace
{
    bool split_pair(const std::string &text, std::string &left, std::string &right)
    {
        const auto eq = text.find('=');
        if (eq == std::string::npos || eq == 0 || eq + 1 == text.size())
            return false;
        left = text.substr(0, eq);
        right = text.substr(eq + 1);
        return true;
    }
}

namespace
{
    // "a-b" (from 1, b may be "end") into 0-based first and last
    bool parse_windows(const std::string &text, ReplayCommand &c)
    {
        const auto dash = text.find('-');
        if (dash == std::string::npos || dash == 0 || dash + 1 == text.size())
            return false;
        try
        {
            std::size_t used = 0;
            const long long a = std::stoll(text.substr(0, dash), &used);
            if (used != dash || a < 1)
                return false;
            c.first = static_cast<std::size_t>(a - 1);
            const std::string b = text.substr(dash + 1);
            if (b == "end")
            {
                c.last = std::numeric_limits<std::size_t>::max();
                return true;
            }
            const long long bb = std::stoll(b, &used);
            if (used != b.size() || bb < a)
                return false;
            c.last = static_cast<std::size_t>(bb - 1);
            return true;
        }
        catch (const std::exception &)
        {
            return false;
        }
    }

    int parse_replay(const std::vector<std::string> &args, ReplayCommand &command, std::string &why, bool from_record)
{
    command = ReplayCommand{};
    std::vector<std::string> positional;
    int changes = 0;
    for (std::size_t k = 0; k < args.size(); k++)
    {
        const std::string &a = args[k];
        const auto value = [&]() -> const std::string *
        {
            if (k + 1 >= args.size())
                return nullptr;
            return &args[++k];
        };
        if (a == "--clock-free")
            command.clock_free = true;
        else if (from_record && a == "--to-end")
            command.to_end = true;
        else if (from_record && (a == "--windows" || a == "--against"))
        {
            const std::string *v = value();
            if (!v)
            {
                why = a + " needs a value";
                return 2;
            }
            if (a == "--against")
                command.against = *v;
            else if (!parse_windows(*v, command))
            {
                why = "--windows needs a-b (window numbers from 1, a <= b, b may be 'end'), not '" + *v + "'";
                return 2;
            }
            else
                command.windows_given = true;
        }
        else if (a == "--set" || a == "--term-scale" || a == "--out")
        {
            const std::string *v = value();
            if (!v)
            {
                why = a + " needs a value";
                return 2;
            }
            if (a == "--out")
            {
                command.out = *v;
                continue;
            }
            changes++;
            std::string left, right;
            if (!split_pair(*v, left, right))
            {
                why = a + " needs <name>=<value>, not '" + *v + "'";
                return 2;
            }
            if (a == "--set")
            {
                command.set_key = left;
                command.set_value = right;
                continue;
            }
            bool known = false;
            for (const std::string &s : scalable_term_sources())
                known = known || s == left;
            if (!known)
            {
                why = "--term-scale: unknown source '" + left + "'; the sources:";
                for (const std::string &s : scalable_term_sources())
                    why += " " + s;
                return 2;
            }
            double kk = 0.0;
            try
            {
                std::size_t used = 0;
                kk = std::stod(right, &used);
                if (used != right.size())
                    throw std::invalid_argument("");
            }
            catch (const std::exception &)
            {
                why = "--term-scale: '" + right + "' is not a number";
                return 2;
            }
            if (!std::isfinite(kk) || kk < 0.0)
            {
                why = "--term-scale: k must be a finite number >= 0, not '" + right + "'";
                return 2;
            }
            command.scale_source = left;
            command.scale_k = kk;
            command.scale_text = right;
        }
        else if (!a.empty() && a[0] == '-' && a.size() > 1 && a[1] == '-')
        {
            why = "unknown option '" + a + "'";
            return 2;
        }
        else
            positional.push_back(a);
    }
    if (changes > 1)
    {
        why = "one change per replay (a list of changes is a list of replays)";
        return 2;
    }
    if (!from_record)
    {
        if (positional.size() != 2)
        {
            why = "a window capture and a parameters file are needed";
            return 2;
        }
        command.capture = positional[0];
        command.params = positional[1];
    }
    else
    {
        if (positional.size() != 3)
        {
            why = "a result (or its record folder), the recording folder and a parameters file are needed";
            return 2;
        }
        command.record = positional[0];
        command.recording = positional[1];
        command.params = positional[2];
        if (command.windows_given == !command.against.empty())
        {
            why = "either --windows a-b (the windows to replay) or --against <capture> (the known answer), one of them";
            return 2;
        }
        if (!command.against.empty() && (command.has_change() || command.clock_free || command.to_end))
        {
            why = "--against compares the rebuilt state only: no change, --clock-free or --to-end with it";
            return 2;
        }
        if (command.to_end && command.last != std::numeric_limits<std::size_t>::max())
        {
            why = "--to-end runs to the run's last window: --windows a-end";
            return 2;
        }
        if (command.to_end && command.out.empty())
        {
            why = "--to-end saves a result: --out <folder> is needed";
            return 2;
        }
    }
    if (command.has_change())
        command.clock_free = true;
    return 0;
}
}

int parse_replay_command(const std::vector<std::string> &args, ReplayCommand &command, std::string &why)
{
    return parse_replay(args, command, why, false);
}

int parse_replay_from_command(const std::vector<std::string> &args, ReplayCommand &command, std::string &why)
{
    return parse_replay(args, command, why, true);
}

std::string replay_from_usage()
{
    return "usage: dMapper-cmd --replay-from <result or record folder> <recording folder> <params.toml> (--windows a-b | --against <capture>)\n"
           "       [--clock-free] [--set <key>=<value> | --term-scale <source>=<k>] [--out <folder>] [--to-end]\n"
           "  --windows a-b       the windows to replay (the log's numbers, from 1; b may be 'end')\n"
           "  --against <capture> the known answer: the state rebuilt before the capture's first window against the capture\n"
           "  --to-end            to the run's last window, then the later stages; the result is saved into --out\n"
           "  --clock-free, --set, --term-scale, --out as for --replay; sources:";
}
