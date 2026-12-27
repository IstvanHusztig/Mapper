#pragma once

// The passage stations (change passage-fit-stage, task 4.1; the method of passage-stations-and-standing-hold D2-D5 and
// revisit-joint-fit D9, D26), ported from tools/passage_stations.py with its constants (PassageRule, passage_faces.h): the
// blind stretches from the windows' readings, the faces across each stretch (passage_faces.h), the epochs and the views
// (groups), the joins of views into maps with the line-of-sight rule, the ties, and the placement of the stretch along its
// direction. The Python is the reference; each function names its Python function, and a difference from it is a fault
// of this port. Positions of the run enter in two places only, as in the Python: the increments of windows that are not
// weak (held by the scans), and the gauge (the stretch starts where the track had it).

#include "imu_sample.h"
#include "passage_faces.h"
#include "run_reporting.h"
#include "structures.h"
#include "window.h"

#include <Eigen/Dense>

#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

// ---- D2: the blind stretches ------------------------------------------------------------------------------------------

// one window's readings as the stations read them (the capture's readings in the Python; present = the window has them)
struct PassageWindowReading
{
    bool present = false;
    bool rest = false;
    double ratio = std::numeric_limits<double>::quiet_NaN();
    Eigen::Vector3d weak = Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());
};

struct PassageStretch
{
    int first = 0, last = 0;    // windows
    Eigen::Vector3d direction;  // horizontal, unit
    int weak = 0;               // weak windows
};

// blind_stretches: windows first..last, weak ones with axes within the tolerance of the running mean, joined over windows
// that are not weak for at most join_gap_s; at least min_stretch_s of weak windows and min_weak_share of the windows
std::vector<PassageStretch> passage_blind_stretches(const std::vector<PassageWindowReading> &readings, const std::vector<double> &start,
                                                    const std::vector<double> &end, const PassageRule &rule);

// a window's readings as the stations read them (the passage stage's track_of): present when the window has readings
PassageWindowReading passage_window_reading(const Window &window);
// passage_blind_stretches on windows, with the readings, start and end the passage stage's track gives them (track_of and
// passage_track): start = the window's first node's time in the nodes of all windows in order, end = the next window's
// start, the last window's the last node's time. Shared by the loop closure (loop_closure_skip_blind_edges), so that it
// finds the stretches the stage places.
std::vector<PassageStretch> passage_blind_stretches(const std::vector<Window> &windows, const PassageRule &rule);

// horizontal: the horizontal part, unit
Eigen::Vector3d passage_horizontal(const Eigen::Vector3d &v);

// ---- D4: epochs and views ---------------------------------------------------------------------------------------------

// a face of one epoch (epochs_of): the linked observations of one face read at the epoch's middle
struct EpochFace
{
    double d = 0.0;
    double speed = std::numeric_limits<double>::quiet_NaN();
    int n = 0, obs = 1;
    bool far = false;
    double across = 0.0, vertical = 0.0;
    bool has_outline = false;
    PassageOutline hit, through;
    int stop = 0, beyond = 0;
    double cover = 0.0;
    int side = 0;
    bool closes = false; // never set on an epoch's face (the Python's .get("closes") is None there)
};

struct PassageEpoch
{
    double t = 0.0;
    std::vector<EpochFace> faces;
};

// epochs_of: per epoch of epoch_s the faces in view at its middle
std::vector<PassageEpoch> passage_epochs(const std::vector<SliceFace> &faces, const PassageRule &rule);

// match: faces of A (distances da) against faces of B (db) for a shift from A to B; one to one, nearest first
struct FaceMatch
{
    int i = 0, j = 0;
    double residual = 0.0;
};
std::vector<FaceMatch> passage_match(const std::vector<double> &da, const std::vector<double> &db, double shift, double tol);

// tie: the shift between two epochs and what competes with it
struct EpochTie
{
    double ta = 0.0, tb = 0.0, shift = 0.0;
    int faces = 0;
    double rms = 0.0;
    std::optional<double> runner_shift;
    int runner_faces = 0;
    bool accepted = false;
    std::vector<std::pair<int, int>> pairs;
};
std::optional<EpochTie> passage_tie(const PassageEpoch &a, const PassageEpoch &b, const PassageRule &rule, std::optional<int> min_faces = {},
                                    std::optional<double> reach = {});

// continuous: two epochs that follow one another show the same view
bool passage_continuous(const PassageEpoch &a, const PassageEpoch &b, const std::optional<EpochTie> &t, const PassageRule &rule);

// a face of a view or of a map (the Python's group face dict)
struct MapFace
{
    double p = 0.0;
    std::vector<double> seen; // sensor places it was seen from
    int n = 0;
    bool blocking = false;
    int stop = 0, beyond = 0;
    double cover = 0.0;
    bool far = false;
    bool has_outline = false;
    PassageOutline hit, through;
    int side = 0;
    bool end = false, closes = false;
    // filled_cells, kept on the face; dropped when its outline changes
    mutable std::optional<std::vector<std::int64_t>> filled;
};

// a view: epochs that follow one another and are tied (groups_of)
struct PassageView
{
    std::vector<PassageEpoch> epochs;
    std::vector<double> offsets; // each epoch's sensor place in the view's frame
    std::vector<MapFace> faces;
    double t0 = 0.0, t1 = 0.0;
};
std::vector<PassageView> passage_views(const std::vector<PassageEpoch> &epochs, const PassageSection &section, const PassageRule &rule);

// face_flags, stops, seen_through, closes, same_face_possible
void passage_face_flags(std::vector<MapFace> &faces, const PassageRule &rule);
template <typename F> bool passage_stops(const F &f, const PassageRule &rule)
{
    return f.stop >= rule.min_stop && f.stop >= rule.stop_share * (f.stop + f.beyond);
}
template <typename F> bool passage_seen_through(const F &f, const PassageRule &rule)
{
    return f.beyond >= rule.min_stop && f.beyond >= rule.through_share * (f.stop + f.beyond);
}
template <typename F> bool passage_closes(const F &f, const PassageRule &rule)
{
    return passage_stops(f, rule) && f.cover >= rule.closed_cover;
}
template <typename A, typename B> bool passage_same_face_possible(const A &fa, const B &fb, const PassageRule &rule)
{
    if ((passage_stops(fa, rule) && passage_seen_through(fb, rule)) || (passage_stops(fb, rule) && passage_seen_through(fa, rule)))
        return false;
    if ((fa.closes || fb.closes) && fa.side * fb.side < 0)
        return false;
    return true;
}

// sight_share_of: the share of face g's sightlines that fall into face f's filled cells and the samples it is taken on;
// nullopt (and 0) when an outline is missing
std::pair<std::optional<double>, int> passage_sight_share(const MapFace &f, const MapFace &g, double df, double dg, const PassageRule &rule);

// one contradiction of score_shift
struct ShiftWhy
{
    std::string kind;
    bool hider = false;     // a face that hides another (else: two matched faces that cannot be one)
    double a = 0.0, b = 0.0; // matched pair: the two places
    double hider_at = 0.0, hidden = 0.0, sensor = 0.0;
    char hider_of = 'a';
    std::optional<double> share;
    int samples = 0;
};
std::string passage_reason_text(const ShiftWhy &w);

// score_shift: B's faces moved by `shift` into A's frame
struct ShiftScoreResult
{
    int matches = 0, bad = 0;
    double rms = 0.0;
    std::vector<FaceMatch> m;
};
ShiftScoreResult passage_score_shift(const std::vector<MapFace> &A, const std::vector<MapFace> &B, double shift, const PassageRule &rule,
                                     std::vector<ShiftWhy> *why = nullptr);

// agreeing_spans: the middles of the stretches of shifts on which min_faces faces agree
std::vector<double> passage_agreeing_spans(const std::vector<double> &pa, const std::vector<double> &pb, double tol, int min_faces);

// a shift of B into A with its score (scored_shifts, best_shift, single_wall_shifts)
struct ScoredShift
{
    double shift = 0.0;
    int matches = 0, bad = 0, score = 0;
    double rms = 0.0;
    bool single = false;
    std::vector<ShiftWhy> why;
    bool has_why = false;
};
std::vector<ScoredShift> passage_scored_shifts(const std::vector<MapFace> &A, const std::vector<MapFace> &B, const PassageRule &rule, bool why = false);
using PassageShiftPossible = std::function<bool(double)>;
std::pair<std::optional<ScoredShift>, std::optional<ScoredShift>> passage_best_shift(const std::vector<MapFace> &A, const std::vector<MapFace> &B,
                                                                                     const PassageRule &rule, const PassageShiftPossible *possible = nullptr);
std::vector<ScoredShift> passage_single_wall_shifts(const std::vector<MapFace> &A, const std::vector<MapFace> &B, const PassageRule &rule,
                                                    const PassageShiftPossible *possible = nullptr);

// a join of map b into map a (build_map)
struct PassageJoin
{
    int a = 0, b = 0;
    double shift = 0.0;
    int matches = 0;
    double rms = 0.0;
    std::optional<ScoredShift> runner;
    bool single = false;
    bool has_place = false;
    double predicted = 0.0, sigma = 0.0;
};

struct PassageVeto
{
    int a = 0, b = 0;
    std::vector<int> views_a, views_b;
    double shift = 0.0;
    int matches = 0;
    double rms = 0.0;
    bool single = false;
    double predicted = 0.0, sigma = 0.0;
};

struct PassageRefused
{
    int a = 0, b = 0;
    ScoredShift best;
    std::optional<ScoredShift> runner;
};

struct PassageContradicted
{
    int a = 0, b = 0;
    double shift = 0.0;
    int matches = 0;
    double rms = 0.0;
    int bad = 0;
    std::vector<ShiftWhy> why;
};

// D9 place_predictor: the shift of map b into map a that the placement with the joins made so far predicts, and its sigma
using PassagePredict = std::function<std::pair<double, double>(const std::vector<int> &comp, const std::vector<double> &origin,
                                                              const std::vector<PassageJoin> &joins, int a, int b)>;

struct PassageMaps
{
    std::vector<int> comp;      // the component (map) of each view
    std::vector<double> origin; // the place of each view's frame in its map
    std::vector<PassageJoin> joins;
    std::vector<PassageRefused> refused; // the pairs left ambiguous in the last round, in the order found
    std::map<int, std::vector<MapFace>> faces;
    std::vector<PassageContradicted> contradicted;
    std::vector<PassageVeto> vetoed;
};

// build_map: views joined into maps of faces, the surest join first
PassageMaps passage_build_map(const std::vector<PassageView> &views, const PassageRule &rule, const PassagePredict *predict = nullptr);

// reach_test: the shifts of map b into map a that a walker can have made between every pair of their views' times
PassageShiftPossible passage_reach_test(const std::vector<PassageView> &views, const std::vector<int> &comp, const std::vector<double> &origin,
                                        int a, int b, const PassageRule &rule);

// candidate_report: every pair of the final maps left ambiguous or vetoed, with its competing shifts
struct PassageCandidate
{
    int a = 0, b = 0;
    std::string why;
    bool has_place = false;
    double predicted = 0.0, sigma = 0.0;
    std::vector<ScoredShift> shifts;
};
std::vector<PassageCandidate> passage_candidate_report(const std::vector<PassageView> &views, const PassageMaps &maps, const PassageRule &rule,
                                                       const PassagePredict *predict = nullptr);

// ---- D5: the placement ------------------------------------------------------------------------------------------------

struct StationTie
{
    double ta = 0.0, tb = 0.0, shift = 0.0, sigma = 0.0;
};
// station_ties: consecutive epochs of every map, in time order
std::vector<StationTie> passage_station_ties(const std::vector<PassageView> &views, const std::vector<int> &comp, const std::vector<double> &origin,
                                             const std::vector<PassageJoin> &joins, const PassageRule &rule);

enum class PassageStep
{
    rest,
    held,
    standing,
    walk
};
const char *passage_step_name(PassageStep kind);

struct PassageOpenSpan
{
    int k0 = 0, k1 = 0;
    double travel = 0.0, sigma = 0.0;
};

struct PassagePlacement
{
    std::vector<double> x, sigma, residuals; // residuals: the ties' rows
};
// place: the sensor's place along the direction at the grid times
PassagePlacement passage_place(const std::vector<double> &grid, const std::vector<PassageStep> &kind, const std::vector<double> &held_step,
                               const std::vector<StationTie> &ties, double x0, const PassageRule &rule,
                               const std::vector<PassageOpenSpan> &open_spans = {});

// place_predictor
PassagePredict passage_place_predictor(const std::vector<PassageView> &views, const std::vector<double> &grid, const std::vector<PassageStep> &kind,
                                       const std::vector<double> &held_step, double x0, const PassageRule &rule);

// keep_unspanned: a step no station spans keeps the odometry's increment. -> the walks no station spans (t0, t1)
std::vector<std::pair<double, double>> passage_keep_unspanned(const std::vector<double> &grid, const std::vector<PassageStep> &kind, std::vector<double> &x,
                                                              const std::vector<double> &along, const std::vector<std::pair<double, double>> &spans);

// bridged_spans: the spans between two consecutive epochs of the main map longer than bridge_report_s
struct PassageBridged
{
    double t0 = 0.0, t1 = 0.0, sigma = 0.0, t_sigma = 0.0;
    std::vector<std::string> unjoined;
};
std::vector<PassageBridged> passage_bridged_spans(const std::vector<PassageView> &views, const std::vector<int> &comp, const std::vector<double> &grid,
                                                  const std::vector<double> &sigma, const PassageRule &rule);

// ---- the run ----------------------------------------------------------------------------------------------------------

// the walk as the stations read it (the Python's Run): every node's time and pose, and the first node of each window
// (first.size() = windows + 1, the last entry the node count)
struct PassageTrack
{
    std::vector<double> t;
    std::vector<Eigen::Matrix3d> R;
    std::vector<Eigen::Vector3d> pos;
    std::vector<std::size_t> first;
    std::vector<PassageWindowReading> readings;
    std::vector<double> start, end; // each window's first node's time; the next window's start (the last: the last node's)
};
PassageTrack passage_track(std::vector<double> t, std::vector<Eigen::Matrix3d> R, std::vector<Eigen::Vector3d> pos, std::vector<std::size_t> first,
                           std::vector<PassageWindowReading> readings);
// the walk of the windows: their nodes' times and poses in order, each window's first node and reading (no node: empty)
PassageTrack passage_track_of(const std::vector<Window> &windows);

// the points of a window as the run left them (the cache's intermediate points: in the node's frame, index_pose = the node
// in its window); false: they could not be read
using PassageWindowPoints = std::function<bool(std::size_t window, std::vector<Point3Di> &points)>;

// standing_reader: gait.detect(imu, 0.1) of tools/gait.py on the IMU samples (times from the first sample) and whether
// the reading at or after a time is "standing". The readings are computed when first asked for.
class PassageStandingReader
{
public:
    explicit PassageStandingReader(const Imu &imu);
    bool standing_at(double t);
    std::size_t readings() const { return times_.size(); }
    // the reading `row`: its time (on the IMU's clock from its first sample) and whether it is standing
    double time_of(std::size_t row) const { return times_[row]; }
    bool standing_row(std::size_t row) { return standing_of(row); }

private:
    std::vector<double> t_, vertical_, times_;
    std::vector<signed char> state_; // -1 not computed, 0 not standing, 1 standing
    double fs_ = 0.0;
    std::size_t ns_ = 0, nm_ = 0;
    bool standing_of(std::size_t row);
};

// what run_stretch gives for one stretch
struct PassageStretchResult
{
    PassageStretch stretch; // its direction as placed (refined by the far faces)
    int used_far_faces = 0;
    double turned_deg = 0.0;
    PassageSection section;
    std::vector<SliceFace> faces;
    std::vector<PassageEpoch> epochs;
    std::vector<PassageView> views;
    PassageMaps maps;
    std::vector<PassageCandidate> candidates;
    std::vector<StationTie> used; // the ties the placement used
    std::vector<double> grid;
    std::vector<PassageStep> kind;
    std::vector<double> x, sigma, along, residuals;
    std::vector<PassageBridged> bridged;
    bool placed = false; // false: no two views tied, the stretch left as the track had it
};
PassageStretchResult passage_run_stretch(const PassageTrack &track, const PassageStretch &s, const PassageRule &rule,
                                         const std::function<bool(double)> &standing_at, const PassageWindowPoints &points, Logger &logger);

// main of passage_stations.py: the stretches, each placed, and every node's position moved along its stretch's direction
struct PassageStationsResult
{
    std::vector<PassageStretch> stretches; // as found (the weak axis)
    std::vector<PassageStretchResult> placed;
    std::vector<Eigen::Vector3d> positions; // every node's position after the placement
};
PassageStationsResult passage_stations(const PassageTrack &track, const PassageRule &rule, const std::function<bool(double)> &standing_at,
                                       const PassageWindowPoints &points, Logger &logger);

// every node's position with the placements of the stretches marked in `use` only (change blind-edges-in-fitted-portions,
// design D4): starting from the track's positions, each such stretch in order moves every node along its direction by its
// placement at the node's time (0 before the stretch, its last move after it: the walk beyond is carried). Each stretch's
// placement is made on the track alone, so a subset composes exactly as the whole does: passage_stations' positions are
// this with every stretch, bit for bit.
std::vector<Eigen::Vector3d> passage_placed_positions(const PassageTrack &track, const std::vector<PassageStretchResult> &placed, const std::vector<bool> &use);
