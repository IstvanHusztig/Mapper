#pragma once

// The command line of a window replay (per-term-probes D31, task 18.1):
//   dMapper --replay <capture> <params> [--clock-free] [--set <key>=<value> | --term-scale <source>=<k>] [--out <folder>]
// One change per replay; a change makes the replay clock-free, and its base too. Parsed before anything is opened: an
// unknown option, a malformed value or two changes is a usage error (exit 2).

#include <cstddef>
#include <limits>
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

    // dMapper --replay-from (per-term-probes 19.3): a run's record and its recording in place of a capture
    std::string record, recording;
    std::size_t first = 0;                                      // --windows a-b, 0-based here
    std::size_t last = std::numeric_limits<std::size_t>::max(); // "end": the run's last window
    bool windows_given = false;
    bool to_end = false;  // --to-end: to the run's last window, then the later stages, saved into --out
    std::string against;  // --against <capture>: the rebuilt state compared with a run's own capture (task 19.2)
};

// args: the words after "--replay". 0: parsed; 2: a usage error, `why` says what
int parse_replay_command(const std::vector<std::string> &args, ReplayCommand &command, std::string &why);
std::string replay_usage();

// The command line of a replay from a run's record (per-term-probes D32, task 19.3):
//   dMapper --replay-from <result or record folder> <recording folder> <params>
//           (--windows a-b | --against <capture>) [--clock-free] [--set <key>=<value> | --term-scale <source>=<k>]
//           [--out <folder>] [--to-end]
// a-b are the log's window numbers (from 1), b may be "end"; --to-end runs to the run's last window and then the later
// stages, and needs --out (where the result is saved). args: the words after "--replay-from". 0 or 2, as above
int parse_replay_from_command(const std::vector<std::string> &args, ReplayCommand &command, std::string &why);
std::string replay_from_usage();
