#pragma once

// The places to check of a saved result, for the result view (per-term-probes 10.3, design D28 and D34): the report's
// places (report_places.h, the same function `--probe report` runs) found from the result's record, and each in plain
// words. The record holds the verdict's flags, the stop reasons, the bends, the velocity chi-square and the solver's
// own readings; it does not hold the start velocity against its prior, so the ranking by the jump along the weak axis
// stays empty here (the places do not use it).

#include "report_places.h"
#include "saved_result.h"

#include <string>
#include <vector>

// The record's windows as the report's rows: verdict_bent, verdict_bent_severely, verdict_fast, verdict_bias_high
// (TRIGGER, CLEAR, NOT MEASURED), stop (lm_stop_name), heading/roll/pitch_bend_deg, velocity_chi2, information_ratio,
// at_rest, weak_axis_x/y/z, result_move_x/y/z (the placed move), duration_s; times from `start_s`. A window without a
// verdict has no flag columns, one without readings no reading columns.
std::vector<ResultWindow> result_windows_of(const std::vector<SavedWindow> &windows, double start_s);

// The same from a whole record, for the report of one run, its times from the first window's first node; with the last
// node each window handed on (handoff, handed_last_x/y/z_m). A window moved again after its solve (place_found_again)
// has no handed-on node: the record holds where it was before that.
std::vector<ResultWindow> windows_of_record(const WindowRecord &record);

// Whether a folder's window record and feature table are of one run (two runs of the command line can write into one
// folder): "" when every value both have is the same (the table writes 9 digits), else the first difference.
std::string other_run_than(const std::vector<ResultWindow> &table, const std::vector<ResultWindow> &record);

struct ResultPlace
{
    ReportPlace place;
    double from_s = 0.0, to_s = 0.0; // its first window's first node and its last window's last node, from start_s
    std::string words;               // what it is, in plain words
};

struct ResultPlaces
{
    std::vector<ResultPlace> places; // in the report's order (D34)
    std::string note;                // why there are none to show (no record, not judged); empty otherwise
};

// The places of a saved result, its times from the trajectory's first node; the loop closure's rule from the result's
// own settings (the built-in ones when its settings file was not read).
ResultPlaces places_of(const SavedResult &result);

// One place in words, e.g. "Weak run, 0:42 to 1:01 (12 windows): the LiDAR held little along one direction, placed
// within +-1.2 m along it; 2 bent (largest 4.1 deg)".
std::string place_words(const ReportPlace &place, double from_s, double to_s);
