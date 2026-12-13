#include "replay_command.h"
#include "window_noise_model.h"

#include <cmath>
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
    return "usage: dMapper --replay <window capture> <params.toml> [--clock-free] [--set <key>=<value> | --term-scale <source>=<k>] "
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

int parse_replay_command(const std::vector<std::string> &args, ReplayCommand &command, std::string &why)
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
    if (positional.size() != 2)
    {
        why = "a window capture and a parameters file are needed";
        return 2;
    }
    command.capture = positional[0];
    command.params = positional[1];
    if (command.has_change())
        command.clock_free = true;
    return 0;
}
