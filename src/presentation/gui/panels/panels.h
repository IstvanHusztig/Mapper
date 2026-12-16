#pragma once

// The window's parts (presentation layer): each function draws one, within an ImGui frame, from the view-model and the
// view's options, and returns what the user asked for. The places come from layout.h.

#include "gui_view_model.h"
#include "node_facts.h"
#include "view_input.h"
#include "widgets.h"

#include <array>
#include <Eigen/Core>

#include <cstddef>

struct Look
{
    const Theme &theme;
    const Fonts &fonts;
};

// what the user asked for in a frame
struct Request
{
    bool load_parameters = false;
    bool edit_settings = false;
    bool load_recording = false;
    bool start = false;
    bool open_result = false;       // in Windows Explorer
    bool open_saved_result = false; // into the result view
    bool toggle_run_panel = false;
    bool toggle_log = false;
    bool app_settings = false; // the Settings window, from the menu
    std::optional<std::size_t> go_to_place; // a place to check clicked in the list (Session::places)
    // the places to check as notes (per-term-probes 10.3b): one deleted, one added at the picked node, the found ones
    // brought back, a note edited (the field left after a change)
    std::optional<std::size_t> delete_place;
    bool add_place = false;
    bool restore_found_places = false;
    bool places_changed = false;
    // a section marked on the trajectory (10.4): started at the picked node, ended at another, or given up
    bool start_section = false;
    bool end_section = false;
    bool cancel_section = false;
    bool minimize = false, maximize = false, close = false; // the window
};

// what the places list needs beside the session (per-term-probes 10.3b)
struct PlacesView
{
    bool result_shown = false; // a saved result is in the view
    bool node_picked = false;  // a node of it is picked: a place can be added there
    int found_missing = 0;     // found places no longer in the list
    std::optional<double> section_from_s; // a section being marked: the time of its first node (from the walk's start)
    bool section_end_ok = false;          // a node other than the first is picked: the section can end there
    std::string save_error;    // why the last change was not saved; empty: saved
};

void run_panel(const Look &look, const ViewArea &area, GuiViewModel &view_model, const Shortcuts &shortcuts, Session &shown, const PlacesView &places,
               std::optional<std::size_t> selected_place, Request &request);
// each located place of the session as a ring with its number, the selected one stronger
void place_markers(const Look &look, const ViewArea &area, const Eigen::Matrix4f &map_to_clip, const Session &session,
                   std::optional<std::size_t> selected, const std::array<float, 3> &place_colour, const std::array<float, 3> &section_colour);
// within the run panel: the stages with their times, the progress and the estimate
void stage_list(const Look &look, GuiViewModel &view_model);
// returns its empty part, by which the window is moved
ViewArea toolbar(const Look &look, const ViewArea &area, Camera &camera, ViewOptions &options, AnalysisOptions &analysis, const Shortcuts &shortcuts, bool running, bool run_panel_open,
                 bool log_open, Request &request);
// the app's own settings in one window (the menu's Settings...): view, theme, analysis, result view; saved as they change.
// Returns where the window is (empty when closed): a press there must reach it, not move the program's window.
ViewArea settings_window(const Look &look, bool &open, AppSettings &settings, bool running);
// a shortcut is being changed in the Settings window: the keys pressed go there only
bool settings_capturing_key();
// minimize, maximize or restore, and close, in place of the system's title bar
void window_buttons(const Look &look, const ViewArea &area, bool maximized, Request &request);
// picked: the picked node, or nullptr
void status_bar(const Look &look, const ViewArea &area, const GuiViewModel &view_model, std::size_t points, const NodeFacts *picked);
// over the view: the cube in its upper right corner; a click on a face sets its view
void view_cube(const Look &look, const ViewArea &area, Camera &camera);
// in orthographic projection: a length in the view's lower left corner
void scale_bar(const Look &look, const ViewArea &area, const Camera &camera);
// The legends, in the view's lower right corner with their lower end at bottom; they return their upper end.
// The point cloud's colours and the values at their ends:
float colour_legend(const Look &look, const ViewArea &area, float bottom, ColourMode mode, const ValueRange &range);
// the trajectory's colours by window:
float window_legend(const Look &look, const ViewArea &area, float bottom, const Session &session);
Colour window_colour(const Theme &theme, WindowState state);
// the picked node: a ring around it, at its place in the view, and what is known of it in the view's upper left corner
void node_marker(const Look &look, const ViewArea &area, const Eigen::Vector2f &at);
void node_card(const Look &look, const ViewArea &area, const NodeFacts &facts);
void scroll_hint();
// the dialog for a new rotation centre; open: opens it
void rotation_center_dialog(Camera &camera, bool open);

// starts a window that fills an area and can't be moved; ImGui::End() ends it
void begin_panel(const char *name, const ViewArea &area, const Colour &background);
