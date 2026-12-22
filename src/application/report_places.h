#pragma once

// The report of one run, part 2: the places to check and the ranked observations (per-term-probes, design D34; frozen
// on 2026-12-12 before any real result was read). A place comes only from evidence that has a limit: a weak run of the
// loop closure's own calculation (E1), a window the verdict flags (E2), a window stopped by the time limit (E3).

#include "loop_closure.h"
#include "run_result.h"

#include <optional>
#include <string>
#include <vector>

enum class PlaceKind
{
    WeakRun, // a weak run, with any flag place merged into it
    Flags    // flagged or time-limited windows only
};

struct ReportPlace
{
    std::string id; // P<first>-<last>
    PlaceKind kind = PlaceKind::Flags;
    int first_window = 0, last_window = 0; // window numbers, inclusive
    int group = 0;                         // 1: a window bent severely; 2: the other weak runs; 3: the other flag places; 4: held by the surface pattern, no flag
    // the weak run's (E1)
    int weak_windows = 0;
    bool held_by_pattern = false; // the surface pattern measured its travel: a mark, not a fault
    double sigma_m = 0.0; // the run's uncertainty along its axis (the loop closure's sigma_m)
    Eigen::Vector3d axis = Eigen::Vector3d::UnitX();
    double duration_s = 0.0;
    // the flags inside the place (E2, E3)
    int bent_severely = 0, bent = 0, fast = 0, bias_high = 0, time_limit = 0;
    int flagged_windows = 0;    // windows with any of E2 or E3
    double largest_bend_deg = 0.0; // the largest of heading, roll and pitch bend inside the place (0 where none measured)
};

enum class ObservationRanking
{
    JumpAlongWeakAxis, // |(solved start velocity - prior) . axis| / sigma along the axis, sigma from the diagonal
    VelocityChi2,
    LargestBend,
    InformationRatio // smallest first
};

struct ReportObservation
{
    int window = 0;
    double value = 0.0;
    std::string place;     // the place it lies in, follows within five windows, or directly precedes; empty: no place
    bool attached = false; // follows the place (a response), not inside it
    bool before = false;   // the window directly before the place
};

struct ReportCoverage
{
    int windows = 0;
    int readable = 0; // windows with readable readings (not at rest, all readings finite)
    int bent_measured = 0, bent_severely_measured = 0, fast_measured = 0, bias_high_measured = 0;
    int jump_ranked = 0, chi2_ranked = 0, bend_ranked = 0, ratio_ranked = 0;
};

struct ReportPlaces
{
    std::vector<ReportPlace> places; // in the order of D34
    // each ranking complete and sorted (the display count only cuts what is shown)
    std::vector<ReportObservation> jump, chi2, bend, ratio;
    ReportCoverage coverage;
    bool solver_readings = false; // the weak runs come from the solver's own readings (else from the table's)
    int weak_runs = 0, flagged_windows = 0, time_limited_windows = 0;
};

// The readings of the loop closure's rule taken from the feature table (information_ratio, weak_axis_*, at_rest,
// result_move_* as the placed move, duration_s), indexed by window number - 1; nullopt where a value is missing.
std::vector<std::optional<WindowReadings>> table_readings(const std::vector<ResultWindow> &windows);

// The places and the observations of one result. solver_readings (indexed by window number - 1), where the result holds
// the solver's own readings, give the weak runs exactly as the loop closure saw them; otherwise the table's are used.
ReportPlaces find_report_places(const std::vector<ResultWindow> &windows, const LoopOdometryRule &rule,
                                const std::vector<std::optional<WindowReadings>> *solver_readings = nullptr);

// How far after a place's last window an observation counts as its response (D34)
constexpr int kAttachWindows = 5;
