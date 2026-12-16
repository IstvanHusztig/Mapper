#pragma once

#include <string>
#include <vector>

// the command-line front end, dMapper-cmd.exe: dMapper-cmd <input_folder> <params.toml> <output_folder> [--from-snapshot <file>]
// --from-snapshot: the odometry is not run; its windows and run state come from an odometry snapshot of an earlier run with
// the same recording and odometry settings (save_odometry_snapshot), then loop closure, consistency and saving run as usual
int run_cli(int argc, char *argv[]);

// dMapper --probe <action> <input>... [options]: the per-term tool's questions on a result's rows (probe_registry.h).
// Exit 0: answered; 1: an input cannot be read or holds no rows the action reads; 2: the action or an option is unknown
// (refused before any input is opened).
int run_probe(int argc, char *argv[]);

// dMapper --replay <window_capture.bin> <params.toml>: runs the captured windows again (window_replay.h) and reports how far
// they come out from the captured run. Exit 0: with the capture's own settings every window is identical bit for bit, or
// the settings differ (then the differences are only reported); 1: the files can't be read, or the same settings gave
// other poses (the replay doesn't reproduce the run).
// Also, per-term-probes D31: [--clock-free] [--set <key>=<value> | --term-scale <source>=<k>] [--out <folder>] (replay_command.h):
// clock-free, one change (which implies clock-free), the files in another folder; every replay writes its windows' final
// poses (<prefix>window_poses.csv). Exit 2 for a malformed command line (nothing opened), 1 also for --set of a key a
// window replay cannot show (named with its reach). args: the words after --replay.
int run_replay(const std::vector<std::string> &args);

// dMapper --replay-from <result or record folder> <recording folder> <params.toml> (--windows a-b | --against <capture>)
//         [--clock-free] [--set <key>=<value> | --term-scale <source>=<k>] [--out <folder>] [--to-end]
// (per-term-probes D32, 19.2-19.3; replay_command.h): the window loop's state before window a rebuilt from a run's record
// (write_window_record) and the recording's cache, then windows a-b run again as --replay runs a capture's, with the same
// options and files (beside the record, or in --out). With the record's own settings the iterations are forced from the
// record and every window must come out bit for bit (exit 1 if not). --to-end: to the run's last window, then the later
// stages, the result saved into --out. --against: the known answer, the rebuilt state compared part by part with a run's
// own capture (exit 1 naming the parts that differ). Exit 2 for a malformed command line, 1 for a record, recording or
// capture that can't be read or doesn't fit.
int run_replay_from(const std::vector<std::string> &args);

// dMapper --replay-loop-closure <loop_closure_capture.bin> <params.toml> <output_folder> [--reject-tries i-j[,i-j...]]: runs the loop closure after the
// registrations again from a capture (loop_closure_replay.h) and writes the trajectory files of a result
// (trajectory_lio_<n>.csv, session_poses.mrp, session_ini_poses.mri), the parameters, loop_closure_edges.json (edges kept
// and dropped) and loop_closure_log.txt to the output folder. Exit 0: done, and with the capture's own loop closure
// settings every node identical bit for bit; 1: the files can't be read, a setting is refused (named), the settings ask
// for registrations the capture doesn't hold (named; nothing written), or the own settings did not reproduce the run.
// --reject-tries: the named captured tries count as rejected registrations (loop_closure_replay.h); a named try the capture
// doesn't hold exits 1 naming it; the comparison with the run then decides nothing (the trajectory is written).
int run_loop_closure_replay(const char *capture_file, const char *params_file, const char *output_folder, const char *reject_tries = nullptr);

// dMapper --replay-passages <loop_closure_capture.bin> <recording folder> <params.toml> <output_folder>
//         [--passage-parts stations|portions|fit] [--passage-state <file> --update <level.iteration>]:
// the loop closure's replay as above (the same refusals and messages), then the passage stage on its trajectory, with the
// windows' points from the recording folder's cache and the IMU from the recording folder; no odometry. Writes what the
// loop closure replay writes, with the trajectory the stage leaves, and the stage's tables (passage_*.csv). The stage's
// settings are asked of settings_refusals as a replay (the rests setting is the capture's). Exit 1 also when a window's
// cache file or the IMU is missing (named), or the stage fails.
int run_passage_replay(const char *capture_file, const char *recording_folder, const char *params_file, const char *output_folder,
                       const char *parts = nullptr, const char *state_file = nullptr, const char *update = nullptr);
