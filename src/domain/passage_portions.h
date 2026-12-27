#pragma once

// The portions of a walk (change passage-fit-stage, task 4.3; the method of passage-fit-portions D1, D3, D8), ported from
// tools/passage_chain.py (PortionRule, Line, near_places, same_place, margin_s, list_portions, portions_rows,
// portions_text) with its constants: the stretches that lie at one place are grouped, each group gets one range (its
// stretches widened by the margin, cut at the walk between the rests and between neighbours), and a range is fitted only
// when it passes a place twice. The Python is the reference; a difference from it is a fault of this port.

#include "window.h"

#include <Eigen/Dense>

#include <optional>
#include <string>
#include <utility>
#include <vector>

// the constants of the listing (PortionRule), named as in the Python; the witness's constants come with the witness
struct PortionRule
{
    double portion_margin_s = 20.0;     // D1: the walk widened on either side of the stretches
    double portion_margin_min_m = 5.0;  // ... lengthened until the walk has covered this much there (0: not lengthened)
    double portion_margin_max_s = 60.0; // ... and at most this long
    double end_handle_s = 10.0;         // D3: two neighbours whose margins overlap are cut in the middle of the sound walk between
                                        //     them when each half is at least this long, else one portion
    double same_place_path_m = 10.0;    // another part of the walk counts as a visit only this far away along the walked path
    double same_place_m = 3.0;          // D1: walked lines within this in plan ...
    double same_place_height_m = 1.5;   // ... and this in height ...
    double same_place_share = 0.2;      // ... over at least this share of the shorter one's path (also: "passes a place twice")
    double visit_gap_s = 12.0;          // D1: another visit is at least this far in time
    double memory_gb_per_s = 0.036;     // D8: recording 9, 7.5 GB for 207.5 s
    double memory_factor = 1.3;
    double path_step_m = 0.25;          // the walked line is read at this step of path
};

// the walked line (Line): node times strictly increasing, positions, the arc length at each node
class PortionLine
{
public:
    PortionLine(std::vector<double> t, std::vector<Eigen::Vector3d> pos);
    Eigen::Vector3d at(double time) const;
    double arc_at(double time) const;
    double length(double t0, double t1) const;
    // the nodes in (t0, t1) and the line at t0 and t1 themselves
    void nodes(double t0, double t1, std::vector<double> &times, std::vector<Eigen::Vector3d> &positions) const;
    // equal steps of path from t0 to t1, ends included
    void samples(double t0, double t1, double step, std::vector<double> &times, std::vector<Eigen::Vector3d> &positions) const;
    // nodes and samples together
    void dense(double t0, double t1, double step, std::vector<double> &times, std::vector<Eigen::Vector3d> &positions) const;
    const std::vector<double> &t() const { return t_; }
    const std::vector<double> &arc() const { return arc_; }

private:
    std::vector<double> t_, x_, y_, z_, arc_;
};

// near_places: per point of A, is there a point of B within the distances, at least min_dt away in time and (with a line)
// at least same_place_path_m away along the walked path
std::vector<bool> portion_near_places(const std::vector<double> &ta, const std::vector<Eigen::Vector3d> &pa, const std::vector<double> &tb,
                                      const std::vector<Eigen::Vector3d> &pb, const PortionRule &rule, double min_dt = 0.0,
                                      const PortionLine *line = nullptr);

// one stretch as the portions read it (read_stretches: number, first and last time)
struct PortionStretch
{
    int n = 0;
    double t0 = 0.0, t1 = 0.0;
};

// same_place: (together, share)
std::pair<bool, double> portion_same_place(const PortionLine &line, const PortionStretch &a, const PortionStretch &b, const PortionRule &rule);

// margin_s: the margin at `edge` on `side` (-1 before, +1 after) inside the walk (t0, t1)
double portion_margin(const PortionLine &line, double edge, int side, const PortionRule &rule, std::pair<double, double> walk);

struct PassagePortion
{
    int n = 0;                        // numbered from 1 in the order of the walk
    std::vector<int> stretches;       // their numbers, by time
    double range[2] = {0.0, 0.0};
    double span[2] = {0.0, 0.0};
    double margins[2] = {0.0, 0.0};
    bool to_fit = false;
    std::string reason;
    double pass_share = 0.0;
    double memory_gb = 0.0;
    std::vector<std::string> notes;
};

// list_portions: the portions of a walk before any fit, in the order of the walk, ranges disjoint; walk = the walk between
// the rests
std::vector<PassagePortion> passage_list_portions(const std::vector<PortionStretch> &stretches, const PortionLine &line, std::pair<double, double> walk,
                                                  const PortionRule &rule = {});

// portions.csv's columns and rows (portions_rows), and the log lines (portions_text, without the free memory)
std::vector<std::string> portion_columns();
std::vector<std::vector<std::string>> portion_rows(const std::vector<PassagePortion> &portions);
std::vector<std::string> portion_text(const std::vector<PassagePortion> &portions);

// fit_range of the chain: the walk between the rests, FIT_AFTER_REST_S (2 s) after the start rest and FIT_BEFORE_REST_S
// (1.5 s) before the end rest; without a rest from the walk's start or to its end (length)
std::pair<double, double> portion_walk(std::optional<std::pair<double, double>> start_rest, std::optional<std::pair<double, double>> end_rest, double length);

// ---- the protected ranges (change blind-edges-in-fitted-portions, design D1) ------------------------------------------

// A range of the walk whose loop edges the loop closure leaves out (loop_closure_skip_blind_edges): the range of a
// portion to be fitted, as window numbers
struct PassageProtectedRange
{
    int portion = 0;                        // the portion's number in the listing
    double t0 = 0.0, t1 = 0.0;              // its range [s]
    int first_window = 0, last_window = 0;  // the first window that ends after t0 to the last that starts before t1
};

// the windows of a time range: the first window whose end lies after t0 to the last whose start lies before t1 (start,
// end: each window's first node's time and the next window's start, as passage_track gives them)
std::pair<int, int> passage_range_windows(const std::vector<double> &start, const std::vector<double> &end, double t0, double t1);

// the listing's constants with the walk a portion is widened by from the settings (passage_fit_margin_s): the loop closure
// and the stage must list by the same one
PortionRule passage_portion_rule(double margin_s);

// The portions of the walk the windows give, by the stage's rule (the stations' PassageRule at its values and the
// PortionRule the stage lists by, passage_portion_rule), and the range of every portion to be fitted: the blind stretches from the readings (passage_blind_stretches),
// the walked line through every node's position (its time to whole
// nanoseconds, as the stage reads it), the whole walk (the first to the last node's time) as the bound, and
// passage_list_portions. Shared by the loop closure (the ranges it protects) and the stage's check (design D3). None
// without a blind stretch (also when no window has readings).
// (passage_faces.h is not included here: it would meet <windows.h>'s near/far through the pipeline's header)
std::vector<PassageProtectedRange> passage_protected_ranges(const std::vector<Window> &windows, const PortionRule &portion_rule = {});

// design D3: every stretch (its first and last window) lies wholly inside one of the ranges
bool passage_stretches_protected(const std::vector<std::pair<int, int>> &stretches, const std::vector<PassageProtectedRange> &ranges);
