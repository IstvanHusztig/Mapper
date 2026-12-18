#pragma once
// The result view's full density for marked sections (per-term-probes 10.2b, design D28; the user, 2026-12-15: only
// for the sections marked for analysis, drawn whole in every frame, nothing dropped while the camera moves), without a
// file or the graphics card: which chunks a section needs, its points within the limit, and which loaded sections go
// first at the limit.

#include "overview_thinning.h"
#include "saved_result.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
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

// the points of a section: those with a time in [from_s, to_s] (and in the ball, if one is given), in time order;
// more than `limit` thinned evenly in time (every k-th point) to at most `limit`, so a section larger than the limit is
// still shown whole, less dense
std::vector<SavedPoint> section_points(const std::vector<SavedPoint> &points, double from_s, double to_s, std::size_t limit,
                                       const std::optional<SectionBall> &ball = std::nullopt);

// Whether a section just read joins the loaded ones (the user, 2026-12-17: never a silent swap). Within the limit (the
// marked points, an app setting) it does; over it only once the user agreed, told that the rest of the cloud is then
// drawn thinner until sections are removed, and only within `room`, the points a frame leaves the sections with the
// overview at its coarsest; beyond that never.
enum class SectionFit
{
    Fits,
    NeedsConsent,
    NoRoom
};
SectionFit section_fit(std::size_t loaded, std::size_t added, std::size_t limit, std::size_t room, bool consent);

// how the marked sections' full density stands, for the places list
struct FullDensityState
{
    std::size_t loaded_points = 0;
    std::size_t limit = 0;          // the sections' points within a frame with the overview whole (measured)
    bool measured = false;          // the limit is known: before, no section is read
    std::size_t waiting = 0;        // read, but over the limit: they wait for the user's consent
    std::size_t waiting_points = 0;
    std::size_t no_room = 0;        // over the room a frame leaves even with the overview at its coarsest
    std::size_t hidden = 0, hidden_points = 0; // loaded but hidden by the user: not drawn, not counted (10.4d)
    // the section being read (10.4d: the user saw nothing while it loaded): its chunk files read and to read
    std::uint64_t reading = 0;
    std::size_t chunks_done = 0, chunks = 0;
    bool over_limit = false;        // the user agreed to go over the limit for this result
    std::string read_error;         // why the last section that could not be read failed ("" when none did since)
};

// The loaded sections and their points. Nothing goes on its own: a section goes when its mark is deleted or changed.
// A hidden one (the user, 2026-12-18: "not each of them should be visible so they are not redrawn") stays in memory
// and is not counted: points() are the shown ones'.
class LoadedSections
{
public:
    void add(std::uint64_t section, std::size_t points);
    std::size_t points() const { return points_; }
    bool holds(std::uint64_t section) const;
    // takes a section out (the user deleted its mark); false if it is not held
    bool remove(std::uint64_t section);
    // its points, if it is held; whether it is shown
    std::optional<std::size_t> points_of(std::uint64_t section) const;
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

// What the overview is drawn on while marked sections are loaded (the user, 2026-12-15: option 2, its estimate from the
// camera close to the section): the overview thinned harder (coarser_levels), so that it and the sections stay within
// the points this machine draws within a frame's 33 ms (FrameCapacity; the user, 2026-12-17: measured, no fixed limit).

// What this machine's graphics card draws within a frame (the user, 2026-12-17: "what should someone do with that
// default who has a 10 times stronger graphics card"): from the card's own time for the clouds of recent frames. It
// changes only by more than a quarter, so that the level drawn and the sections' limits do not follow every frame.
class FrameCapacity
{
public:
    static constexpr double frame_ms = 33.0;             // a frame while the view moves (design D28)
    // a frame of fewer points is counted as this many: its time is mostly the frame's fixed cost, not its points
    static constexpr std::size_t least_points = 50000;
    static constexpr std::size_t frames = 30;             // the recent frames judged
    static constexpr std::size_t first_frames = 5;        // before so many, nothing is known
    // one frame's clouds: the points drawn and the card's time for them [ms]; true when points() changed
    bool measured(std::size_t points, double ms);
    // the points drawn within frame_ms by the slower frames (the 90th percentile of the time per point); none until
    // measured on first_frames frames
    std::optional<std::size_t> points() const { return points_; }

private:
    std::deque<double> per_point_ms_;
    std::optional<std::size_t> points_;
};

// The coarser level to draw the overview at (the user, 2026-12-17: the finest the measured frame allows): 0 while nothing
// is measured or when all fits; otherwise the first level at which the overview's points and the sections' stay
// within `within` (FrameCapacity::points); the coarsest when none does. shown_at[l]: the overview's points drawn at
// level l (shown_at[0] all of them).
int overview_level(const std::array<std::size_t, coarser_grid_levels + 1> &shown_at, std::size_t section_points, std::optional<std::size_t> within);
// the points the marked sections may have in all with the overview as it is drawn without them (their limit: beyond it
// the overview is drawn thinner, after the user agreed; master review of 12e81a05: not the whole overview, which a
// large result's overview may exceed alone), and with the overview at its coarsest (their room); 0 where not even
// that fits
std::size_t section_limit(const std::array<std::size_t, coarser_grid_levels + 1> &shown_at, std::size_t within);
std::size_t section_room(const std::array<std::size_t, coarser_grid_levels + 1> &shown_at, std::size_t within);

// a marked section to read (SectionBook::next): the limit and the spot's radius as they are when it is read
struct SectionRead
{
    std::uint64_t id = 0, result = 0;
    double from_s = 0.0, to_s = 0.0;
    std::size_t limit = 0;
    std::optional<SectionBall> ball;
};

// where a section stands (SectionBook::status)
enum class SectionStatus
{
    None,    // not asked (unloaded, or of another result)
    Asked,   // waiting its turn to be read
    Reading,
    Waiting, // read, over the limit: waits for the user's consent
    NoRoom,  // read, over the room even with the overview at its coarsest
    Shown,
    Hidden
};

// what became of a section read (SectionBook::file)
enum class SectionFiled
{
    Loaded,      // joins the loaded ones: the view adds it
    Waits,       // over the limit: waits for the user's consent
    NoRoom,      // over the room even with the overview at its coarsest: waits until room is made
    GivenUp,     // its mark was deleted while it was read
    OtherResult, // asked for a result no longer shown
    Failed       // could not be read (FullDensityState::read_error)
};

// The full density's book of one shown result (the threading check of 2026-12-17: these decisions out of the window's
// view-model, testable without a thread; the caller holds a lock around every call): the sections asked, the one being
// read, those loaded and those waiting over the limit, the user's consent and the room. A waiting section keeps only
// its count of points; it is read again when it may join. Nothing goes on its own (the user, 2026-12-17).
class SectionBook
{
public:
    // the sections belong to this result from now on (0: none shown); those of another are given up, the one being
    // read too. The budget and the room stay: they are the window's.
    void belong_to(std::uint64_t result);
    std::uint64_t result() const { return result_; }
    // the sections' limit (section_limit, from the measured frame) and the detail around a spot (app setting): a change
    // reads the waiting sections again, their counts being of the old values. Nothing is read before the first: no
    // section is judged against a limit not yet measured. True when there is something to read.
    bool set_budget(std::size_t limit, float spot_radius_m);
    // the room a frame leaves the sections (section_room), unknown until set: unknown, no section is judged to have no
    // room. A change judges the waiting ones again. True when there is something to read.
    bool set_room(std::size_t room);
    // a section of the result `result`, a spot's pass if `spot` is given: its number, or 0 when the book belongs to
    // another result
    std::uint64_t ask(std::uint64_t result, double from_s, double to_s, const std::optional<Eigen::Vector3f> &spot);
    // the next section to read, now marked as being read; none when nothing is asked
    std::optional<SectionRead> next();
    bool has_requests() const { return budget_set_ && !requests_.empty(); } // none read before the first budget
    bool reading() const { return reading_ != 0; }
    // the section read (`points` of them, or the error that stopped the read): where it goes
    SectionFiled file(const SectionRead &read, std::size_t points, const std::string &error);
    // its mark deleted or changed: out of every list (one being read is given up); true when a loaded one went, which
    // frees room: back within the limit the consent goes, the waiting ones are judged again
    bool drop(std::uint64_t section);
    // the user agreed to go over the limit: the waiting sections that fit the room are read again. True when there is
    // something to read.
    bool consent();
    // asked, being read (not given up), waiting or loaded
    bool wanted(std::uint64_t section) const;
    // a loaded section shown again (10.4d): within the limit it is; over it only with the consent, within the room
    // (as a new one); Fits when it is shown now (or was, or is not loaded)
    SectionFit show(std::uint64_t section);
    // hidden: not drawn and not counted; the room it frees judges the waiting ones again (true: something to read). One
    // not loaded yet is loaded hidden when it comes (its place hidden; never drawn or judged meanwhile).
    bool hide(std::uint64_t section);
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
    struct Waiting
    {
        Ask ask;
        std::size_t points = 0;
    };
    std::size_t room() const;
    // one section larger than the limit is thinned to it; to the room when the overview alone fills the frame
    std::size_t read_limit() const;
    // the waiting sections whose counts the new values can change go back to be read, the others are judged again
    bool read_waiting_again(bool radius_changed);
    // the waiting sections that may join now go back to be read (in their order, each counted for the next)
    bool judge_waiting();

    std::uint64_t result_ = 0;
    std::uint64_t next_id_ = 0; // over the book's life: a number is never given twice
    std::size_t limit_ = 0;
    bool budget_set_ = false;
    float radius_m_ = 0.0f;
    std::optional<std::size_t> room_;
    bool consent_ = false;
    std::vector<Ask> requests_;
    std::uint64_t reading_ = 0;
    std::optional<Ask> being_read_;
    bool reading_given_up_ = false;
    std::vector<Waiting> waiting_;
    LoadedSections loaded_;
    std::vector<std::uint64_t> hide_on_load_; // hidden before they were loaded
    std::string read_error_;
};
