#pragma once

// The result view's overview thinned by the cloud's shape (per-term-probes design D28, the user 2026-12-15): the inside
// of large flat surfaces on the coarsest grid, rough faces halfway, and lines, small objects, creases and the rims of
// surfaces on the finest; over a cap of points the grids are raised from the fine end, never a part of the walk dropped.
// Each cell of the coarsest grid is judged from the fine cloud's points in a ball around its own points. The logic has
// no file; the cells' work goes through the ParallelExecutor port, and the result does not depend on it.

#include "saved_result.h"
#include "service_ports.h"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

struct OverviewGrids
{
    double finest_m = 0.025;  // lines, small objects, creases, rims
    double coarsest_m = 0.10; // the inside of large flat surfaces; also the cells' size
};

// The rule's constants (design D28; simulated in its review of 2026-12-15).
struct OverviewShapeRule
{
    double flat_limit_m = 0.03;      // a ball at most this thick is flat; up to twice it rough
    double ball_cells = 1.5;         // the ball's radius in coarsest grids,
    double ball_finest = 3.0;        // and at least this many finest grids
    std::size_t min_points = 12;     // in the ball
    double min_spread = 0.3;         // of the radius: the root of the middle eigenvalue
    double max_offset = 0.2;         // of the radius: the points' centroid from the ball's centre, within their plane
    double off_plane_flat = 0.05;    // share of the points farther than twice the flat limit from the plane, at most
    double off_plane_rough = 0.20;
    double max_bend_deg = 15.0;      // against the neighbouring cells' planes
};

enum class CellKind
{
    Flat = 0,   // inside a clean surface: the coarsest grid
    Rough = 1,  // halfway
    Detail = 2, // the finest
};

// what a cell's ball measured
struct CellShape
{
    std::size_t points = 0;
    double thickness_m = 0.0;
    double spread = 0.0;    // over the radius
    double offset = 0.0;    // over the radius
    double off_plane = 0.0; // share
    double lift_m = 0.0;    // the ball's centre (the cell's own points) off the ball's plane; flat at most twice the flat
                            // limit (a clean wall's cells up to 3.2 cm, the outliers of a 5 cm rough face 9 cm)
    double bend_deg = 0.0;
    bool has_plane = false; // filled, centred and at most twice the flat limit thick
    CellKind kind = CellKind::Detail;
};

struct OverviewThinned
{
    std::vector<SavedPoint> points;       // in the fine cloud's order
    std::array<double, 3> grids_m{};      // the grid each kind was thinned on, by CellKind
    bool raised = false;                  // over the cap: coarser than asked
    std::array<std::size_t, 3> cells{};   // the cells of each kind
    std::array<std::size_t, 3> kept{};    // the points kept of each kind
    bool judged = true;                   // false with equal grids: one even grid, every point counted as flat
    // why a cell is not flat (the first test it fails, in this order): detail for few points, not spread, off centre,
    // bent, thicker than twice the flat limit, too many points off the plane; rough for thick, lifted, off the plane
    std::array<std::size_t, 6> detail_because{};
    std::array<std::size_t, 3> rough_because{};
    // the cells whose ball is filled and centred, by their thickness in millimetres (the last: 100 mm or more)
    std::array<std::size_t, 101> thickness_mm{};
};

// one line of the above, for the log: the cells and points of each kind, why not flat, the thickness quantiles
std::string describe_overview(const OverviewThinned &thinned);

// The cells' shapes, keyed as `cell_key` gives; fine: one point per voxel of the finest grid.
struct OverviewCells
{
    std::vector<std::uint64_t> keys;
    std::vector<CellShape> shapes;
    std::vector<std::uint32_t> cell_of_point; // for each fine point, its index into keys/shapes
};

OverviewCells judge_cells(const std::vector<SavedPoint> &fine, const OverviewGrids &grids, const OverviewShapeRule &rule,
                          ParallelExecutor &parallel, const std::atomic<bool> *cancel = nullptr);

// `fine` holds one point per voxel of the finest grid, in time order. A cancel throws "reading the result was cancelled".
OverviewThinned thin_by_shape(const std::vector<SavedPoint> &fine, const OverviewGrids &grids, std::size_t max_points,
                              ParallelExecutor &parallel, const std::atomic<bool> *cancel = nullptr,
                              const OverviewShapeRule &rule = OverviewShapeRule{});

const char *cell_kind_name(CellKind kind);

// Raised whenever the rule's code changes what it keeps, so that overviews saved by an earlier build are built again.
constexpr int overview_rule_version = 1;

// the rule's constants in a fixed order, for the key of a saved overview
std::vector<double> overview_rule_values(const OverviewShapeRule &rule = OverviewShapeRule{});

// The overview thinned harder while marked sections are loaded (per-term-probes 10.2b, the user 2026-12-15, option 2 of
// the measured 10 M): its grids raised further from the fine end, as the cap raises them. Level l thins on a grid of
// the finest times 1.5^l; the inside of flat surfaces (already on the coarsest grid) keeps its points until the raised
// grid passes it.
constexpr int coarser_grid_levels = 7;
double coarser_grid_m(double finest_m, int level);

// For each point, in the overview's order: on how many of the coarser grids it is still kept (0 to coarser_grid_levels).
// Each level keeps one point per voxel of its grid, the first among those the level below kept, so the points of a
// level are those of every finer one.
// (over a minute for 60 million points: cancelled it throws, as thin_by_shape does)
std::vector<std::uint8_t> coarser_levels(const std::vector<SavedPoint> &points, double finest_m, const std::atomic<bool> *cancel = nullptr);
