#pragma once

// `dMapper --probe <action> <input>... [options]` (per-term-probes, design D12, D13): the per-term tool's questions, found
// by name. The selection (D12) names the inputs and what to read of them; times are turned into window numbers once, and
// the output names the windows it took. An unknown action or option ends the command before any input is opened.

#include "probe_rows.h"
#include "term_queries.h"

#include <functional>
#include <iosfwd>
#include <optional>
#include <string>
#include <utility>
#include <vector>

struct ProbeSelection
{
    std::vector<std::string> inputs;                  // result folders, window_terms.csv or probe_rows.csv files
    std::optional<std::pair<int, int>> windows;       // --windows a-b (or a)
    std::optional<std::pair<double, double>> seconds; // --seconds t0-t1 (or t), turned into the windows it meets where the rows have them
    std::string state;                                // --state guess|result
    std::string motion;                               // --motion shift|stretch|curve|turn
    std::string unknown;                              // --unknown along|side|up|roll|pitch|yaw|...
    std::string source;                               // --source (dominates)
    std::string producer;                             // --producer odometry|revisit|...
    TermQuantity by = TermQuantity::Stiffness;        // --by stiffness|contribution
    double least = 0.5;                               // --min (dominates)
    int top = 20;                                     // --top (fights, dominates)
    bool csv = false;                                 // --csv: the table as CSV, the title and notes as '# ' lines
};

// what an action prints
struct ProbeTable
{
    std::string title;
    std::vector<std::string> columns;
    std::vector<std::vector<std::string>> rows;
    std::vector<std::string> notes;
};

struct ProbeAction
{
    std::string name;
    std::string summary;
    std::string reads; // the probe whose rows the action needs ("window_terms or share"); its check is `accepts`
    std::function<bool(const ProbeRow &)> accepts;
    bool needs_source = false;
    std::function<ProbeTable(const ProbeSelection &, const std::vector<ProbeRow> &)> run;
};

// every action, in the order `--probe` lists them
const std::vector<ProbeAction> &probe_actions();
const ProbeAction *find_probe_action(const std::string &name);

struct ProbeCommand
{
    const ProbeAction *action = nullptr;
    ProbeSelection selection;
    std::string error; // not empty: the command is refused (an unknown action or option, a missing value)
};

// the arguments after --probe
ProbeCommand parse_probe_command(const std::vector<std::string> &args);

// the usage text, listing every action
std::string probe_usage();

using ProbeInputLoader = std::function<std::vector<ProbeRow>(const std::string &input)>;

// Runs the arguments after --probe: refused (exit 2) before any input is opened when the action or an option is unknown;
// exit 1 when an input cannot be read or holds no rows the action reads; 0 otherwise. The table goes to `out`, a refusal
// or a failure to `err`.
int run_probe_command(const std::vector<std::string> &args, const ProbeInputLoader &load, std::ostream &out, std::ostream &err);

// the table as aligned text, or with csv as CSV (title and notes as lines starting with '# ')
void print_probe_table(const ProbeTable &table, std::ostream &out, bool csv = false);

// The windows a time range covers, of one producer's rows (empty: all): those whose span [start, end) meets it (a single
// time: the window that holds it). A window's span is its rows' t0 to the next window's start; the last one's to its
// rows' latest t1.
// nullopt: no window meets the range.
std::optional<std::pair<int, int>> windows_of_seconds(const std::vector<ProbeRow> &rows, std::pair<double, double> seconds,
                                                      const std::string &producer = "");
