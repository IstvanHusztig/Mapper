#pragma once
// The result view's full density for marked sections (per-term-probes 10.2b, design D28; the user, 2026-12-15: only
// for the sections marked for analysis, drawn whole in every frame, nothing dropped while the camera moves), without a
// file or the graphics card: which chunks a section needs, its points, and the book of the sections asked and loaded.

#include "overview_thinning.h"
#include "saved_result.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

// a chunk's time on the recording's clock: its first and last node
struct ChunkTimes
{
    double first_s = 0.0, last_s = 0.0;
};

// the chunks whose time overlaps [from_s, to_s], in their order: a section of the walk needs only these
std::vector<std::size_t> chunks_covering(const std::vector<ChunkTimes> &chunks, double from_s, double to_s);

// a ball around a spot, in the result's coordinates (the user, 2026-12-17): a spot's passes keep only the points in
// it, what is compared between the passes; a pass's time alone holds everything the sensor saw then, tens of metres
// around
struct SectionBall
{
    Eigen::Vector3f centre = Eigen::Vector3f::Zero();
    float radius_m = 0.0f;
    bool holds(const Eigen::Vector3f &p) const { return (p - centre).squaredNorm() <= radius_m * radius_m; }
};

// the points of a section: those with a time in [from_s, to_s] (and in the ball, if one is given), in time order
std::vector<SavedPoint> section_points(const std::vector<SavedPoint> &points, double from_s, double to_s,
                                       const std::optional<SectionBall> &ball = std::nullopt);

// how the marked sections' full density stands, for the places list
struct FullDensityState
{
    std::size_t loaded_points = 0;
    std::size_t hidden = 0, hidden_points = 0; // loaded but hidden by the user: not drawn (10.4d)
    // a section is being read (10.4d: the user saw nothing while it loaded): its chunk files read and to read
    bool reading = false;
    std::size_t chunks_done = 0, chunks = 0;
};

// The loaded sections and their points. Nothing goes on its own: a section goes when its mark is deleted or changed.
// A hidden one (the user, 2026-12-18: "not each of them should be visible so they are not redrawn") stays in memory
// and points() are the shown ones'.
class LoadedSections
{
public:
    void add(std::uint64_t section, std::size_t points);
    std::size_t points() const { return points_; }
    bool holds(std::uint64_t section) const;
    // takes a section out (the user deleted its mark); false if it is not held
    bool remove(std::uint64_t section);
    // it is held and shown
    bool shown(std::uint64_t section) const;
    // shown or hidden; false if it is not held or already so
    bool set_shown(std::uint64_t section, bool shown);
    std::size_t hidden() const;
    std::size_t hidden_points() const;

private:
    struct Entry
    {
        std::uint64_t section;
        std::size_t points;
        bool shown = true;
    };
    std::size_t points_ = 0;
    std::vector<Entry> entries_;
};

// The first coarser level at which the overview's points and the sections' stay within `within`, the coarsest when none
// does; 0 without `within`. shown_at[l]: the overview's points at level l (shown_at[0] all of them). Only render_bench
// compares such levels; the window draws by cubes (design D37).
int overview_level(const std::array<std::size_t, coarser_grid_levels + 1> &shown_at, std::size_t section_points, std::optional<std::size_t> within);
// a marked section to read (SectionBook::next): the spot's radius and the points the memory holds when it is read
struct SectionRead
{
    std::uint64_t id = 0, result = 0;
    double from_s = 0.0, to_s = 0.0;
    std::size_t most_points = 0;
    std::optional<SectionBall> ball;
};

// where a section stands (SectionBook::status)
enum class SectionStatus
{
    None,     // not asked (unloaded, or of another result)
    Asked,    // waiting its turn to be read
    Reading,
    NoMemory, // not loaded: more points than the free memory holds
    Failed,   // could not be read (the log says why)
    Shown,
    Hidden
};

// what became of a section read (SectionBook::file)
enum class SectionFiled
{
    Loaded,      // joins the loaded ones: the view adds it
    NoMemory,    // more points than the memory holds: not loaded, never thinned
    GivenUp,     // its mark was deleted while it was read
    OtherResult, // asked for a result no longer shown
    Failed       // could not be read
};

// The full density's book of one shown result (the threading check of 2026-12-17: these decisions out of the window's
// view-model, testable without a thread; the caller holds a lock around every call): the sections asked, the one being
// read, those loaded and those that could not be. A section is loaded with every point or not at all; only the memory
// bounds it (the user, 2026-12-18, design D37: the cubes keep the frame short). Nothing goes on its own, and one not
// loaded is asked again only by the user.
class SectionBook
{
public:
    // the sections belong to this result from now on (0: none shown); those of another are given up, the one being
    // read too
    void belong_to(std::uint64_t result);
    std::uint64_t result() const { return result_; }
    // the detail around a spot (app setting), for the passes read from now on
    void set_spot_radius(float radius_m) { radius_m_ = radius_m; }
    // a section of the result `result`, a spot's pass if `spot` is given: its number, or 0 when the book belongs to
    // another result
    std::uint64_t ask(std::uint64_t result, double from_s, double to_s, const std::optional<Eigen::Vector3f> &spot);
    // the next section to read, now marked as being read; none when nothing is asked. most_points: what the memory
    // holds now
    std::optional<SectionRead> next(std::size_t most_points);
    bool has_requests() const { return !requests_.empty(); }
    bool reading() const { return reading_ != 0; }
    // the section read (`points` of them, more than its most_points when the reader stopped there, or the error that
    // stopped the read): where it goes
    SectionFiled file(const SectionRead &read, std::size_t points, const std::string &error);
    // its mark deleted or changed: out of every list (one being read is given up); true when a loaded one went
    bool drop(std::uint64_t section);
    // asked, being read (not given up), loaded, or tried and not loaded: not to be asked again
    bool wanted(std::uint64_t section) const;
    // a loaded section drawn or not (10.4d); one not loaded yet comes as it was last set
    void set_shown(std::uint64_t section, bool shown);
    // where one section stands, for its box
    SectionStatus status(std::uint64_t section) const;
    std::size_t loaded_points() const { return loaded_.points(); }
    FullDensityState state() const;

private:
    struct Ask
    {
        std::uint64_t id = 0;
        double from_s = 0.0, to_s = 0.0;
        std::optional<Eigen::Vector3f> spot;
    };
    struct NotLoaded
    {
        std::uint64_t id = 0;
        SectionStatus why = SectionStatus::Failed;
    };

    std::uint64_t result_ = 0;
    std::uint64_t next_id_ = 0; // over the book's life: a number is never given twice
    float radius_m_ = 0.0f;
    std::vector<Ask> requests_;
    std::uint64_t reading_ = 0;
    bool reading_given_up_ = false;
    std::vector<NotLoaded> not_loaded_;
    LoadedSections loaded_;
    std::vector<std::uint64_t> hide_on_load_; // hidden before they were loaded
};
