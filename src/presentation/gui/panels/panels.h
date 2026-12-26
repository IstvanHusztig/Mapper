#pragma once

// The window's parts (presentation layer): each function draws one, within an ImGui frame, from the view-model and the
// view's options, and returns what the user asked for. The places come from layout.h.

#include "downloader_tab.h"
#include "gui_view_model.h"
#include "merge_choice.h"
#include "node_facts.h"
#include "place_marks.h"
#include "run_view.h"
#include "surface_placing.h"
#include "tab_book.h"
#include "tab_closing.h"
#include "view_input.h"
#include "widgets.h"

#include <array>
#include <Eigen/Core>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

struct Look
{
    const Theme &theme;
    const Fonts &fonts;
};

// Merge pressed: what is merged, and the two results' tabs
struct MergeStart
{
    MergeAsk ask;
    std::array<std::uint64_t, 2> tabs{};
};

// what the user asked for in a frame
struct Request
{
    bool load_parameters = false;
    bool edit_settings = false;
    bool load_recording = false;
    bool start = false;
    bool leave_queue = false; // the tab in front's run doesn't wait any more
    bool open_result = false;       // in Windows Explorer
    bool open_saved_result = false; // into the result view
    bool rebuild_overview = false;  // the shown result opened again with the overview's density as set now (10.6e)
    bool toggle_run_panel = false;
    bool toggle_log = false;
    bool app_settings = false; // the Settings window, from the menu
    PlaceRequest places; // the places to check and the marked sections (per-term-probes 10.3b, 10.4)
    // the tabs (design D38)
    std::optional<std::string> tab_type;  // the dropdown's choice: what "+" adds, and an empty tab in front's type
    std::optional<std::uint64_t> tab_front; // a tab clicked
    std::optional<std::uint64_t> tab_close; // its close button
    bool keep_tab = false;                  // Cancel in the countdown of a tab whose run goes
    bool tab_add = false;                   // "+": a tab of the dropdown's type
    bool minimize = false, maximize = false, close = false; // the window
    // merging two results (merge-two-clouds)
    bool merge_dialog = false;          // the Point cloud menu's Merge cloud...
    std::optional<MergeStart> merge;
    bool save_merge = false, discard_merge = false;
    DownloadRequest downloads; // the Downloader's tab (scan-downloader)
    std::optional<Eigen::Vector3f> look_at; // a place in the view, moved there
};

// the Processing tab's left panel (design D38): parameters, recording, Start, the stages, the result card
void run_panel(const Look &look, const ViewArea &area, GuiViewModel &view_model, const Shortcuts &shortcuts, Request &request);
// the Results tab's left panel: the result's folder, its loading, the overview density, the places to check
void result_panel(const Look &look, const ViewArea &area, const GuiViewModel &view_model, Session &shown, const PlacesView &places,
                  ResultViewOptions &result_view, Request &request);
// the tabs (design D38): the type "+" adds, in the upper left corner
void tab_type_dropdown(const Look &look, const ViewArea &area, const TabBook &tabs, Request &request);
// the row of tabs under the toolbar, with a close button each and "+" at its end; returns its empty part, by which the
// window is moved
ViewArea tab_strip(const Look &look, const ViewArea &area, const TabBook &tabs, Request &request);
// at the top of the view while a tab whose run goes is being closed: the countdown with its Cancel, then that it stops
void tab_closing_box(const Look &look, const ViewArea &view, const TabClosing &closing, const std::string &title, int seconds_left, Request &request);
// The dialog that merges two of the open results: it stays open while the tabs are switched. Returns where it is (empty
// when closed), as settings_window.
ViewArea merge_dialog(const Look &look, bool &open, MergeChoice &choice, const std::vector<MergeCloud> &clouds, const MergeState &state, Request &request);
// the left panel of the preview's tab: the clouds with their colours, what the fit found, Save and Discard
void merge_preview_panel(const Look &look, const ViewArea &area, const MergeState &state, const std::array<std::string, 2> &names, Request &request);
// the Downloader's tab, in the view's place: the login, the scans, the destination, the progress
void downloader_panel(const Look &look, const ViewArea &area, DownloaderForm &form, const DownloaderView &view, Request &request);
// within the result panel: the places to check of the shown result, each in a box that opens and closes
void places_list(const Look &look, Session &shown, const PlacesView &places, PlaceRequest &request);
// the map's menu of marks on a right-clicked node (open: ImGui::OpenPopup(marks_menu_id)); what the user chose
inline constexpr const char *marks_menu_id = "##marks";
// what the map's menu asked for: a mark, or the crosshair started (10.4b, D36)
struct MarksMenuChoice
{
    PlaceRequest marks;
    std::optional<PlacingFor> placing; // the crosshair (opened on the cloud)
    bool rotation_at_node = false;     // the rotation point at the node the menu was opened on
};
MarksMenuChoice marks_menu_popup(const MarksMenu &menu);
// what place_markers draws: the app settings' colours; while points behind surfaces are hidden (10.6p) not the places
// whose number is hidden (hidden_places) nor the sections' lines, which are drawn in the map then
struct PlaceMarkers
{
    std::array<float, 3> place_colour, section_colour;
    bool section_lines = true;
    std::vector<bool> hidden;
};
// each located place of the session as a ring with its number, the selected one stronger
void place_markers(const Look &look, const ViewArea &area, const Eigen::Matrix4f &map_to_clip, const Session &session,
                   std::optional<std::size_t> selected, const PlaceMarkers &markers);
// the crosshair while a spot or the rotation point is placed (10.4b, D36): lying on the surface under the cursor (tilted
// with it where it is flat), with what is placed and, behind the first surface, how far behind; at the cursor what to do
// when there is no surface or the points are being sorted
void placing_crosshair(const Look &look, const ViewArea &area, const Eigen::Matrix4f &map_to_clip, const SurfacePlacing &placing);
// within the run panel: the stages with their times, the progress and the estimate
void stage_list(const Look &look, GuiViewModel &view_model);
// what the toolbar shows as on or off
struct ToolbarState
{
    bool running = false;
    bool panel_open = true, log_open = false;
    std::string merge_blocked; // why Merge cloud... can't be opened now; empty: it can
    bool analysis = true; // the Analysis menu (a run's options): only with a Processing tab in front (design D38)
};
// returns its empty part, by which the window is moved
ViewArea toolbar(const Look &look, const ViewArea &area, Camera &camera, ViewOptions &options, AnalysisOptions &analysis, const Shortcuts &shortcuts,
                 const ToolbarState &state, Request &request);
// the app's own settings in one window (the menu's Settings...): view, theme, analysis, result view; saved as they change.
// Returns where the window is (empty when closed): a press there must reach it, not move the program's window.
ViewArea settings_window(const Look &look, bool &open, AppSettings &settings);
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
