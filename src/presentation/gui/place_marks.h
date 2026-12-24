// The places to check and the sections the user marks on a shown result (per-term-probes 10.3b, 10.4): what the list
// and the map's menu offer, and the changes they ask for, applied to the session and saved with the result. No ImGui
// here: the panels draw from it and hand the user's choices back, and the tests drive it without a window.
#pragma once

#include "card_book.h"
#include "colour.h"
#include "place_exporter.h"
#include "spot_seen.h"
#include "scene.h"

#include <Eigen/Core>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <vector>
#include <optional>
#include <set>
#include <string>

class OpenResult;

// a spot placed with the crosshair (10.4b, D36): where (the session's coordinates) and when (the recording's clock)
struct SpotAt
{
    Eigen::Vector3f position = Eigen::Vector3f::Zero();
    double time_s = 0.0;
};

// a part of the walk clicked in a spot's box, on the recording's clock
struct PassAt
{
    double from_s = 0.0, to_s = 0.0;
};

// what the user asked of the places, in the list or in the map's menu
struct PlaceRequest
{
    std::optional<std::size_t> go_to_place;   // a place clicked in the list (Session::places)
    std::optional<PassAt> go_to_pass;
    std::optional<std::size_t> colour_by_pass; // this spot's points by their pass, or no longer (10.5, D39)
    std::optional<std::size_t> delete_place;
    bool add_place = false;                   // at the picked node
    std::optional<SpotAt> add_spot;           // placed with the crosshair (10.4, D35; 10.4b, D36)
    bool restore_found_places = false;        // the found places deleted before, back at the list's end
    bool places_changed = false;              // a title, symptom or note edited
    bool start_section = false, end_section = false, cancel_section = false; // a section, at the picked node
    std::string edited_field;                 // the field typed in this frame: "<place id>:title" or ":note"; empty: none
    bool undo = false, redo = false;          // the list's last change taken back, or done again (10.4, D35)
    // its full density (10.4d): shown, hidden, unloaded (the note stays) or loaded again (also
    // one that could not be loaded)
    std::optional<std::size_t> show_place, hide_place, unload_place, reload_place;
    std::optional<std::size_t> export_place;  // all its recorded points into a file (10.6h)
};

// where a place's full density stands, for its box (10.4d): its ranges by status
struct PlaceDensity
{
    std::size_t ranges = 0, asked = 0, reading = 0, no_memory = 0, failed = 0, shown = 0, hidden = 0;
};
std::vector<PlaceDensity> place_density(const Session &session, const OpenResult &opened);

// What to export of place k of the shown result (10.6h): its ranges, a spot's ball of this radius, and a file name made
// of its number and title in the result's folder; none for a place without points of its own (a found one, a node).
std::optional<PlaceExport> export_of(const Session &session, std::size_t k, float spot_radius_m, const std::filesystem::path &result_folder);

// what the places list needs beside the session
struct PlacesView
{
    bool result_shown = false;            // a saved result is in the view
    int found_missing = 0;                // found places no longer in the list
    std::optional<std::size_t> selected;  // the place last clicked
    std::optional<double> section_from_s; // a section being marked: the time of its first node (from the walk's start)
    std::string save_error;               // why the last change was not saved; empty: saved
    double spot_near_m = 10.0;            // a spot's passes: the walk within this distance
    float spot_detail_m = 1.5f;           // its points are loaded within this distance from now on; set by the window
    std::vector<SpotSeen> seen;           // per place, a spot's: the passes that measured it (10.5)
    std::function<const std::vector<CardLine> &(std::size_t place)> card; // set by the window; asked only for an open box
    std::optional<std::size_t> by_pass;   // the spot whose points have their passes' colours
    std::string deleted;                  // "Place 3 deleted", until the next change; empty: none
    bool can_undo = false, can_redo = false;
    bool reading_held = false; // a run computes: nothing is read for a result; set by the window
    bool opening = false; // another result is being read: the list can't change until it is shown
    FullDensityState full_density; // set by the window from the view-model
    std::vector<PlaceDensity> density; // per place, set by the window (place_density)
    PlaceExporter::Progress exporting; // set by the window
};

// the colour of each pass of a spot (10.5b): the one the user picked, else the theme's (pass_colours)
std::vector<Colour> colours_of_passes(const ScenePlace &spot, const std::vector<SpotPass> &passes, const Theme &theme);
// the user picked this one
void pick_pass_colour(ScenePlace &spot, const SpotPass &pass, const Colour &colour);

// a spot whose points, and the parts of the trajectory they were measured from, are drawn in the colours of its passes
// (10.5, D39; 10.5b)
struct ColouredSpot
{
    std::vector<std::uint64_t> sections; // its loaded ranges
    std::vector<float> borders;          // between its passes, as CloudPoint::time_s
    std::vector<std::array<float, 2>> walked; // each pass's part of the walk, from and to, as TrajectoryNode::time_s
    std::vector<Colour> pass_colours;    // one per pass
    // the colour of the walk at this time (TrajectoryNode::time_s); nullptr: no pass
    const Colour *of_walk(float time_s) const;
    bool colours(std::uint64_t section) const { return std::find(sections.begin(), sections.end(), section) != sections.end(); }
};

// the map's menu on a right-clicked node: what it offers
struct MarksMenu
{
    bool start = false;      // Start a section here (no section started)
    bool finish = false;     // End the section here, Cancel the section (a section started)
    bool end_allowed = false; // the node is not the section's first
    std::optional<std::size_t> delete_section; // a marked section holds the node
    bool section_hidden = false, section_unloaded = false; // its full density (10.4d)
    bool on_cloud = false;    // opened with no node under the cursor: Mark a spot... (and Cancel the section)
};
MarksMenu marks_menu(const Session &session, std::optional<std::size_t> section_from, std::size_t node);

// what the run found where the user marked (10.4, D35), for a section's or a spot's box: "No automatic warning here",
// "Found here too: place 2, ...", or "Not judged: <why>" for a result without its readings; empty for any other place
// card: what is said of it besides (card()); "No automatic warning here" is left out where that warns
CardLine found_at_mark(const Session &session, std::size_t k, const std::vector<CardLine> &card = {});

class PlaceMarks
{
public:
    // another result: nothing selected, no section started, no save error
    void forget();
    // the list leaves the view for another result: a save that failed gets its last try, then forget (a run's start does
    // the two apart: a refused start keeps the list)
    void leave(Session &session, OpenResult &opened);
    // a save that failed gets its last try; if that fails too, why the changes since the last save are lost (logged by
    // leave; the run's start logs it after the log is cleared); empty: nothing was lost
    std::string last_try(Session &session, OpenResult &opened);
    static constexpr std::size_t undo_steps = 100;
    // what the list shows; a selection or a started section that the session no longer holds is dropped first
    // opening: another result is being read (its last try was made when it was asked for): nothing changes until it is
    // shown, or until the open fails and this list stays (master review of 15fc9e81)
    PlacesView view(const Session &session, bool result_shown, bool opening = false);
    // the requests applied to the session (picked: its picked node, if any) and the list saved when it changed; true
    // when the view must be drawn again
    bool apply(const PlaceRequest &request, Session &session, std::optional<std::size_t> picked, OpenResult &opened);
    // the full density of every marked section of the shown result, asked for once each; a spot's passes only around
    // it (the detail around a spot, app setting)
    static void ask_full_density(Session &session, OpenResult &opened);
    // the full density's show, hide, unload and load again from a box or the map's menu (10.4d); no change of the list
    static void density(const PlaceRequest &request, Session &session, OpenResult &opened);
    static void hide_place(ScenePlace &p, Session &session, OpenResult &opened);
    static void show_place(ScenePlace &p, Session &session, OpenResult &opened);
    static void unload_place(ScenePlace &p, OpenResult &opened);
    // place k gone to from the list: selected, and a section's full density asked again if it was given up
    void go_to(std::size_t k, Session &session, OpenResult &opened);
    // a save that failed (the file held by another program, a full disk) tried again every 2 s, from the frame at now
    // (seconds); true while it waits, with the time of the next try in retry_at
    bool retry_save(Session &session, OpenResult &opened, double now);
    double retry_at() const { return next_retry_; }
    // the report written again once the passes of a spot are known, after a list saved here: a spot is saved before its
    // points are loaded. Every frame; opening a result alone writes nothing
    void follow_report(const Session &session, OpenResult &opened);
    // at exit: one more try of a save that failed
    void flush_save(Session &session, OpenResult &opened);

    void open_menu(std::size_t node)
    {
        menu_node_ = node;
        menu_on_cloud_ = false;
    }
    // the menu with no node under the cursor: the crosshair places the spot (10.4b, D36)
    void open_cloud_menu() { menu_on_cloud_ = true; }
    MarksMenu menu(const Session &session) const;
    // the spot coloured by its passes; none when the user chose none or hid it, or no pass is known (yet)
    std::optional<ColouredSpot> coloured_spot(const Session &session, const Theme &theme);
    // what the run recorded at place k (10.6, D40); empty while the session does not show this result
    const std::vector<CardLine> &card(const Session &session, const std::shared_ptr<const SavedResult> &result, std::uint64_t result_number, std::size_t k);
    // how near the walk must come to a spot for a pass (the app setting spot_near_m)
    void set_spot_near_m(double near_m) { spot_near_m_ = near_m; }
    std::optional<std::size_t> section_from() const { return section_from_; }
    void select(std::optional<std::size_t> place) { selected_ = place; }
    std::optional<std::size_t> selected() const { return selected_; }

private:
    bool delete_place(std::size_t k, Session &session, OpenResult &opened);
    bool add_place(Session &session, std::optional<std::size_t> picked);
    bool add_spot(Session &session, const SpotAt &spot);
    // the spot coloured by its passes chosen, or no longer; true when asked
    bool toggle_colour(const PlaceRequest &request, const Session &session);
    // the list before the change applied now goes on the undo stack, except while one field is typed in (one step)
    void record_step(const std::string &field, const Session &session);
    // the list as it was: a place still there keeps its loaded ranges, one that went drops them, one that came back asks
    void restore(std::vector<ScenePlace> places, Session &session, OpenResult &opened);
    bool undo_redo(const PlaceRequest &request, Session &session, OpenResult &opened);
    bool section(const PlaceRequest &request, Session &session, std::optional<std::size_t> picked);

    std::optional<std::size_t> selected_;
    std::optional<std::size_t> section_from_; // a section being marked: its first node
    std::size_t menu_node_ = 0;               // the node the menu was opened on
    bool menu_on_cloud_ = false;              // the menu was opened with no node under the cursor
    double spot_near_m_ = 10.0;
    SpotSeenBook seen_;
    CardBook cards_;
    std::string by_pass_; // the id of the spot coloured by its passes; empty: none
    void save_now(Session &session, OpenResult &opened);
    // the report of the places into the result folder (10.7)
    void write_report(const Session &session, OpenResult &opened);
    std::optional<std::set<std::string>> reported_; // the spots whose passes the last report has; empty: none written since the result was opened

    std::vector<std::vector<ScenePlace>> undo_, redo_; // the list before each change, without loaded ranges
    std::vector<ScenePlace> before_;                    // the list after the last change applied (or as the result opened)
    std::uint64_t tracked_result_ = 0;                  // the result before_ belongs to
    std::string last_field_;                            // the field the last step typed in
    std::string deleted_;
    bool opening_ = false;

    std::string save_error_;
    bool unsaved_ = false;     // the last save failed and may succeed later
    double next_retry_ = -1.0; // < 0: not yet scheduled
};
