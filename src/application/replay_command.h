#pragma once

// The command line of a window replay (per-term-probes D31, task 18.1):
//   dMapper --replay <capture> <params> [--clock-free] [--set <key>=<value> | --term-scale <source>=<k>] [--out <folder>]
// One change per replay; a change makes the replay clock-free, and its base too. Parsed before anything is opened: an
// unknown option, a malformed value or two changes is a usage error (exit 2).

#include <string>
#include <vector>

struct ReplayCommand
{
    std::string capture, params;
    bool clock_free = false;
    std::string set_key, set_value;  // --set
    std::string scale_source;        // --term-scale
    double scale_k = 1.0;
    std::string out;                 // --out: where the replay's files go (default: next to the capture)

    bool has_change() const { return !set_key.empty() || !scale_source.empty(); }
    // the change as the run's name carries it: "set:<key>=<value>", "scale:<source>=<k as typed>", "" without one
    std::string change_name() const;
    std::string scale_text; // k as typed, for the name
};

// args: the words after "--replay". 0: parsed; 2: a usage error, `why` says what
int parse_replay_command(const std::vector<std::string> &args, ReplayCommand &command, std::string &why);
std::string replay_usage();
