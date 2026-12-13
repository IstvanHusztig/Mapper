#pragma once

// The files of the probes' row form (per-term-probes, design D6): probe_rows.csv (written and read here and by
// tools/probe_lib.py, doubles written exactly so that a reread row equals the written one) and the odometry's
// window_terms.csv, read into rows as tools/term_probes.py converts it.

#include "probe_rows.h"

#include <filesystem>
#include <iosfwd>
#include <string>
#include <vector>

// A CSV file as text fields (quoted fields as Python's csv module writes them): the header, then each line's fields.
// Throws std::runtime_error when it cannot be read or is empty.
std::vector<std::vector<std::string>> read_csv_lines(const std::filesystem::path &file, std::vector<std::string> &header);

// probe_rows.csv: the columns, then one line per row. Throws std::runtime_error when it cannot be written.
// The header and the rows can also be written apart, to a file that grows window by window.
void write_probe_rows_header(std::ostream &out);
void append_probe_rows(std::ostream &out, const std::vector<ProbeRow> &rows);
void write_probe_rows_csv(const std::filesystem::path &file, const std::vector<ProbeRow> &rows);

// Throws std::runtime_error when the file cannot be read or is not a probe rows file.
std::vector<ProbeRow> read_probe_rows_csv(const std::filesystem::path &file);

// An odometry window_terms.csv in the row form (producer and stage odometry, probe window_terms, t0 = t1 = the window's
// time_s). Throws std::runtime_error when the file cannot be read or is not such a table.
std::vector<ProbeRow> read_window_terms_csv(const std::filesystem::path &file, const ProbeRunInfo &run);

// An odometry window_features.csv's travel directions in the row form (window_direction_rows: along_x, along_y, and
// fallback where the result moved less than 1 cm horizontally). Throws std::runtime_error when it is not such a table.
std::vector<ProbeRow> read_window_directions_csv(const std::filesystem::path &file, const ProbeRunInfo &run);

// The run this build writes rows for: its name, the odometry settings' hash (odometry_snapshot_file.h, as hex) and this
// build's commit (with "+changes" when built from a tree with uncommitted changes).
struct OdometryConfig;
ProbeRunInfo this_build_run_info(const std::string &run, const OdometryConfig &config);

// The run a result folder holds: its name, and the commit of its results JSON (build_info.git_commit, with "+changes"
// when git_uncommitted_changes is true); "not recorded" where the folder has none.
ProbeRunInfo result_run_info(const std::filesystem::path &folder);

// The rows of one input: a probe_rows.csv, a per-term table (known by its header: window_terms.csv, a replay's
// <name>_window_terms.csv, a fixture), or a result
// folder holding probe_rows.csv or its own window_terms.csv, or else a capture's folder holding one replay's
// <params name>_probe_rows.csv (several: refused, naming them). With a window_terms.csv the
// window_features.csv beside it (same prefix) gives the windows' directions, where it is there. Throws std::runtime_error with
// what it looked for when there is nothing to read.
std::vector<ProbeRow> load_probe_input(const std::filesystem::path &input);
