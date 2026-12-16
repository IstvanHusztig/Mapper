// The places to check and the sections the user marks on a shown result (per-term-probes 10.3b, 10.4): what the list
// and the map's menu offer, and the changes they ask for, applied to the session and saved with the result. No ImGui
// here: the panels draw from it and hand the user's choices back, and the tests drive it without a window.
#pragma once

#include "scene.h"

#include <cstddef>
#include <optional>
#include <string>

class GuiViewModel;

// what the user asked of the places, in the list or in the map's menu
struct PlaceRequest
{
    std::optional<std::size_t> go_to_place;   // a place clicked in the list (Session::places)
    std::optional<std::size_t> delete_place;
    bool add_place = false;                   // at the picked node
    bool restore_found_places = false;        // the found places deleted before, back at the list's end
    bool places_changed = false;              // a title, symptom or note edited
    bool start_section = false, end_section = false, cancel_section = false; // a section, at the picked node
};

// what the places list needs beside the session
struct PlacesView
{
    bool result_shown = false;            // a saved result is in the view
    int found_missing = 0;                // found places no longer in the list
    std::optional<std::size_t> selected;  // the place last clicked
    std::optional<double> section_from_s; // a section being marked: the time of its first node (from the walk's start)
    std::string save_error;               // why the last change was not saved; empty: saved
};

// the map's menu on a right-clicked node: what it offers
struct MarksMenu
{
    bool start = false;      // Mark a place here, Start a section here (no section started)
    bool finish = false;     // End the section here, Cancel the section (a section started)
    bool end_allowed = false; // the node is not the section's first
    std::optional<std::size_t> delete_section; // a marked section holds the node
};
MarksMenu marks_menu(const Session &session, std::optional<std::size_t> section_from, std::size_t node);

class PlaceMarks
{
public:
    // another result: nothing selected, no section started, no save error
    void forget();
    // the list leaves the view for another result: a save that failed gets its last try, then forget (a run's start does
    // the two apart: a refused start keeps the list)
    void leave(Session &session, GuiViewModel &view_model);
    // what the list shows; a selection or a started section that the session no longer holds is dropped first
    PlacesView view(const Session &session, bool result_shown);
    // the requests applied to the session (picked: its picked node, if any) and the list saved when it changed; true
    // when the view must be drawn again
    bool apply(const PlaceRequest &request, Session &session, std::optional<std::size_t> picked, GuiViewModel &view_model);
    // the full density of every marked section of the shown result, asked for once each
    static void ask_full_density(Session &session, GuiViewModel &view_model);
    // place k gone to from the list: selected, and a section's full density kept or, if it went at the limit, asked again
    void go_to(std::size_t k, Session &session, GuiViewModel &view_model);
    // a save that failed (the file held by another program, a full disk) tried again every 2 s, from the frame at now
    // (seconds); true while it waits, with the time of the next try in retry_at
    bool retry_save(Session &session, GuiViewModel &view_model, double now);
    double retry_at() const { return next_retry_; }
    // at exit: one more try of a save that failed
    void flush_save(Session &session, GuiViewModel &view_model);

    void open_menu(std::size_t node) { menu_node_ = node; }
    MarksMenu menu(const Session &session) const { return marks_menu(session, section_from_, menu_node_); }
    std::optional<std::size_t> section_from() const { return section_from_; }
    void select(std::optional<std::size_t> place) { selected_ = place; }
    std::optional<std::size_t> selected() const { return selected_; }

private:
    bool delete_place(std::size_t k, Session &session, GuiViewModel &view_model);
    bool add_place(Session &session, std::optional<std::size_t> picked);
    bool section(const PlaceRequest &request, Session &session, std::optional<std::size_t> picked);

    std::optional<std::size_t> selected_;
    std::optional<std::size_t> section_from_; // a section being marked: its first node
    std::size_t menu_node_ = 0;               // the node the menu was opened on
    void save_now(Session &session, GuiViewModel &view_model);

    std::string save_error_;
    bool unsaved_ = false;     // the last save failed and may succeed later
    double next_retry_ = -1.0; // < 0: not yet scheduled
};
