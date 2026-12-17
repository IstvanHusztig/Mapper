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
    std::size_t limit = 0;          // the marked points (app setting)
    std::size_t waiting = 0;        // read, but over the limit: they wait for the user's consent
    std::size_t waiting_points = 0;
    std::size_t no_room = 0;        // over the room a frame leaves even with the overview at its coarsest
    bool over_limit = false;        // the user agreed to go over the limit for this result
    std::string read_error;         // why the last section that could not be read failed ("" when none did since)
};

// The loaded sections and their points. Nothing goes on its own: a section goes when its mark is deleted or changed.
class LoadedSections
{
public:
    void add(std::uint64_t section, std::size_t points);
    std::size_t points() const { return points_; }
    bool holds(std::uint64_t section) const;
    // takes a section out (the user deleted its mark); false if it is not held
    bool remove(std::uint64_t section);

private:
    struct Entry
    {
        std::uint64_t section;
        std::size_t points;
    };
    std::size_t points_ = 0;
    std::vector<Entry> entries_;
};

// What the overview is drawn on while marked sections are loaded (the user, 2026-12-15: option 2, its estimate from the
// camera close to the section): the overview thinned harder (coarser_levels), so that it and the sections stay within
// the points that draw within a frame's 33 ms.

// the points drawn within 33 ms in 95 % of frames at this point size, the worse of two cameras (the whole map in view,
// close to a marked section), measured on Livox 4 with a section of 4.5 M points at 1920 x 1080 (design D28): 6.6 M at
// 1.4 px, 5.9 M at 4 and at 6 px; linear between them, the nearest beyond
double points_within_frame(float size_px);

// The coarser level to draw the overview at: 0 without sections (the overview whole, as without marks) or when all
// fits; otherwise the first level at which the overview's points and the sections' stay within points_within_frame;
// the coarsest when none does. shown_at[l]: the overview's points drawn at level l (shown_at[0] all of them).
int overview_level(const std::array<std::size_t, coarser_grid_levels + 1> &shown_at, std::size_t section_points, float size_px);
// the points the marked sections may have in all with the overview at its coarsest level, within a frame (0 if not even
// that fits); over the limit the sections may grow up to it (section_fit)
std::size_t section_room(const std::array<std::size_t, coarser_grid_levels + 1> &shown_at, float size_px);

// a marked section to read (SectionBook::next): the limit and the spot's radius as they are when it is read
struct SectionRead
{
    std::uint64_t id = 0, result = 0;
    double from_s = 0.0, to_s = 0.0;
    std::size_t limit = 0;
    std::optional<SectionBall> ball;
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
    // the marked points and the detail around a spot (app settings): a change reads the waiting sections again, their
    // counts being of the old values. True when there is something to read.
    bool set_budget(std::size_t limit, float spot_radius_m);
    // the room a frame leaves the sections (section_room), unknown until set: unknown, no section is judged to have no
    // room. A change judges the waiting ones again. True when there is something to read.
    bool set_room(std::size_t room);
    // a section of the result `result`, a spot's pass if `spot` is given: its number, or 0 when the book belongs to
    // another result
    std::uint64_t ask(std::uint64_t result, double from_s, double to_s, const std::optional<Eigen::Vector3f> &spot);
    // the next section to read, now marked as being read; none when nothing is asked
    std::optional<SectionRead> next();
    bool has_requests() const { return !requests_.empty(); }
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
    // the waiting sections that may join now go back to be read (in their order, each counted for the next)
    bool judge_waiting();

    std::uint64_t result_ = 0;
    std::uint64_t next_id_ = 0; // over the book's life: a number is never given twice
    std::size_t limit_ = 0;
    float radius_m_ = 0.0f;
    std::optional<std::size_t> room_;
    bool consent_ = false;
    std::vector<Ask> requests_;
    std::uint64_t reading_ = 0;
    std::optional<Ask> being_read_;
    bool reading_given_up_ = false;
    std::vector<Waiting> waiting_;
    LoadedSections loaded_;
    std::string read_error_;
};
