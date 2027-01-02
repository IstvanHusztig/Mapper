// dMapper: LiDAR + IMU mapping. Computes the trajectory and point cloud of a recording folder
// (lidar*.laz + imu*.csv) and saves them as a result folder (session.mjs, trajectories, LAZ point clouds).
// This file: the GUI's window, its frame loop and its layout; the panels are in panels/.

#include "app.h"
#include "app_settings.h"

// before glad, which would define APIENTRY on its own; without the min and max macros
#ifdef _WIN32
#define NOMINMAX
#include <windows.h>
#include <shellapi.h>
#endif

#include "click_gate.h"
#include "file_dialogs.h"
#include "full_density.h"
#include "overview_thinning.h"
#include "frame_schedule.h"
#include "gui_view_model.h"
#include "download_follower.h"
#include "downloader_tab.h"
#include "merge_follower.h"
#include "panels/log_panel.h"
#include "panels/panels.h"
#include "panels/settings_editor.h"
#include "hidden_marks.h"
#include "keep_awake.h"
#include "picking.h"
#include "renderer.h"
#include "run_follower.h"
#include "run_view.h"
#include "live_pivot.h"
#include "session_places.h"
#include "surface_placing.h"
#include "tbb_executor.h"
#include "view_input.h"
#include "widgets.h"
#include "window_frame.h"

#include <dmapper_version.h>
#include <glad/gl.h>
#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_internal.h> // ImGui::ClosePopupsOverWindow
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
#include <portable-file-dialogs.h>

#include <algorithm>
#include <iomanip>
#include <array>
#include <map>
#include <atomic>
#include <cstdlib>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <iterator>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace fs = std::filesystem;

namespace
{
    const std::string window_title = "dMapper " + dmapper_version();

    // folder of the running executable (the build copies default_settings.toml next to it)
    fs::path exe_folder()
    {
#ifdef _WIN32
        wchar_t buffer[MAX_PATH];
        const DWORD n = GetModuleFileNameW(nullptr, buffer, MAX_PATH);
        if (n > 0 && n < MAX_PATH)
            return fs::path(std::wstring(buffer, n)).parent_path();
#endif
        return fs::current_path();
    }

    // The window's content and its frame loop. The window must be open, with its OpenGL context current.
    class App
    {
    public:
        // run_changed is set by the run's worker thread when there is something new to show
        App(GuiViewModel &view_model, GLFWwindow *window, std::atomic<bool> &run_changed, const fs::path &settings_file);
        ~App();

        // until the user closes the window
        void run();
        int frames_drawn() const { return frames_drawn_; }

    private:
        // the run panel on the left, the toolbar above the view, the log panel and the status bar below
        struct FrameLayout
        {
            float width = 0.0f, height = 0.0f, panel = 0.0f, tools = 0.0f, tabs = 0.0f, status = 0.0f, log = 0.0f;
            float type = 0.0f; // the tab type dropdown's width, in the upper left corner
            ViewArea view;
        };

        void draw_frame();
        void begin_imgui_frame(const Theme &colours);
        FrameLayout frame_layout(int width, int height) const;
        // the run panel, the toolbar, the Settings window, the window's buttons, the log
        void follow_log_file();
        void draw_panels(const Look &look, const FrameLayout &layout, Request &request);
        // the tab type dropdown, the toolbar, the window's buttons and the row of tabs
        void draw_top(const Look &look, const FrameLayout &layout, Request &request);
        // the left panel of the tab in front: Processing's or the result's with its places
        void draw_left_panel(const Look &look, const FrameLayout &layout, Request &request);
        // ---- the tabs (design D38) ----
        bool results_in_front() const { return tabs_.front().type == results_type; }
        bool processing_in_front() const { return tabs_.front().type == processing_type; }
        bool downloader_in_front() const { return tabs_.front().type == downloader_tab_type; }
        bool preview_in_front() const { return tabs_.front().type == MergeFollower::preview_type; }
        // ---- merging two results (merge-two-clouds) ----
        void draw_merge(const Look &look, const ViewArea &view, Request &request);
        void act_on_merge(const Request &request);
        // the preview comes to the front once it is fitted, the merged result once it is saved
        void follow_merge(const ViewArea &view);
        void act_on_tabs(const Request &request);
        // after the tab in front changed from this one: its camera, colour mode and pick kept, the new one's brought back
        void switch_from(std::uint64_t tab);
        // the view of the tab now in front brought back (kept when it was left), else its pick cleared
        void restore_front_view();
        void show_front_tab();
        void close_tab(std::uint64_t tab);
        void follow_closing();
        // what a tab held goes: its setup or its result, its marks (saved), its points
        void drop_contents(std::uint64_t tab);
        // the tabs follow what was picked or opened and the run going; the panels and the view the tab in front
        void follow_tabs();
        // the runs, their queue and their results (RunFollower); true if there is more to do soon
        bool follow_runs(bool visible);
        // the shown result's trajectory node within reach of a click, if the trajectory is shown
        void find_trajectory_nodes(ViewClick &click, const ViewArea &view, const Eigen::Matrix4f &map_to_clip);
        // a left click picks a node, a right click opens the marks menu (the rotation point is set from its menus, the user
        // 2026-12-17: no Ctrl + click any more)
        void view_clicks(const ViewArea &view, const Eigen::Matrix4f &map_to_clip);
        void open_marks_menu(const std::optional<NodePick> &node);
        // the click to act on in this frame: while points behind surfaces are hidden (10.6n) one on a trajectory node
        // waits in the gate for the frame's depths, which draw_map answers once the clouds are drawn
        std::optional<ViewClick> take_view_click(const ViewArea &view, const Eigen::Matrix4f &map_to_clip);
        void answer_click();
        KeepAwake keep_awake_; // while scans are copied or processed
        ClickGate click_gate_;
        // the crosshair (10.4b, D36): its keys, the cursor, the surface under it; a click places, a right click cancels
        void placing_frame(const ViewArea &view, const Eigen::Matrix4f &map_to_clip);
        // Esc ends the placing, Tab and Shift+Tab step through the surfaces; true while it goes on
        bool placing_keys();
        bool placing_clicks();
        void placed(const Placed &placed);
        // the crosshair started from the map's menu; Tab and Esc are its own while it lasts, not ImGui's navigation
        void start_placing(PlacingFor purpose);
        // the node's menu: the rotation point there (the user, 2026-12-17: in place of Ctrl + right click)
        void rotation_at_picked_node();
        void end_placing();
        // the places' requests, from the list or the map's menu (per-term-probes 10.3b, 10.4)
        void apply_marks(PlaceRequest request);
        void go_to_place(const PlaceRequest &request, const ViewArea &view);
        // over the view: the marks, the picked node, the legends, the cube; the status bar
        void draw_view_overlays(const Look &look, const FrameLayout &layout, const Eigen::Matrix4f &map_to_clip);
        void draw_marks(const Look &look, const ViewArea &view, const Eigen::Matrix4f &map_to_clip);
        std::optional<NodeFacts> picked_node_card(const Look &look, const ViewArea &view, const Eigen::Matrix4f &map_to_clip);
        void draw_legends(const Look &look, const ViewArea &view);
        void modal_dialogs(const Look &look, const Request &request);
        // frames the next moments need though nothing is pressed
        void request_timed_frames(double now);
        // the requests that act after the frame: file dialogs, a run, the panels, the theme
        void act_on(const Request &request, bool was_dark);
        void choose_dialog(const Request &request);
        void window_requests(const Request &request);
        // what differs from the file; now: also within a second of the last time
        void save_settings(bool now);
        // in the view's area
        void draw_map(const ViewArea &area, int window_height);
        // the shown sessions' point clouds
        void draw_clouds(const Scene &scene, const ViewArea &area);
        // the right button pressed in this frame: how far away what is drawn there is (Camera::grab); after the clouds
        void grab_under_mouse();
        // while a run is shown live, the rotation point moves with the red cross, the run's last finished pose (10.6r)
        void follow_red_cross(const Scene &scene);
        void draw_trajectory(const Session &session, std::vector<Vertex> &lines);
        // the graphics card holds the clouds of the tab in front and of the one before it, so flipping between two is
        // immediate (design D38)
        bool on_card(const Scene &scene, std::size_t session) const;
        // the chunks whose points changed, uploaded again
        void upload_chunks(const Scene &scene);
        // the main cloud as drawn now: its cubes by their distance (design D37)
        DrawnCloud drawn_cloud() const { return {options_.point_cloud, drawn_spacing_px_}; }
        // the spacing of this frame: at rest cloud_spacing_px, while the view moves as the graphics card keeps up
        void choose_spacing(const Eigen::Matrix4f &map_to_clip);
        // the marked sections into the card (those whose marks went out)
        void upload_sections(const Scene &scene);
        std::vector<Vertex> map_axes() const;
        std::vector<Vertex> rotation_cross() const;
        void hide_marks();
        void draw_section_lines(const ViewArea &area);
        std::vector<bool> hidden_places_; // whose number a surface covered in the last frame
        // the file dialogs: they handle the window's messages while they are open, so never within a frame
        void open_dialog();
        void load_parameters_file();
        void pick_recording();
        void pick_saved_result();
        void pick_destination(); // of the scans the Downloader copies
        void ask_export(const PlaceRequest &request); // its save dialog opens after the frame
        void save_exported_place();
        void start_run();
        void open_result() const;
        // the shown result opened again with the overview's density as set now (10.6e)
        void rebuild_overview();

        GuiViewModel &view_model_;
        GLFWwindow *window_;
        std::atomic<bool> &run_changed_;

        Camera camera_;
        static inline const std::string processing_type = "Processing", results_type = "Results";
        TabBook tabs_;
        TabClosing closing_; // the tab whose run goes, being closed
        // what a tab not in front keeps of the view (design D38): the tab in front's is the window's own
        struct TabView
        {
            Camera camera;
            ColourMode colour = ColourMode::Height;
            std::optional<NodePick> pick;
        };
        std::map<std::uint64_t, TabView> tab_views_;
        fs::path settings_file_;
        AppSettings settings_, saved_settings_; // saved: as they are in the file
        double next_save_ = 0.0;
        ViewOptions &options_ = settings_.view;
        ViewInput view_input_;
        Fonts fonts_;
        float scale_ = 1.0f;          // the screen's content scale
        bool style_outdated_ = true;  // the theme or the scale has changed
        bool &run_panel_open_ = settings_.run_panel_open;
        bool &log_open_ = settings_.log_open;
        LogPanel log_panel_;
        SettingsEditor settings_editor_;
        bool settings_window_open_ = false; // the app's settings (the menu's Settings...)
        bool close_menus_ = false;          // the title bar was pressed: the next frame closes the open menus
        ViewArea settings_window_area_;     // where the Settings window is; empty when closed
        bool own_window_buttons_ = false; // the system's title bar is gone
        ViewArea drag_areas_[2];          // where the mouse moves the window: above the run panel's fields, in the toolbar
        RunView run_view_;
        RunFollower run_follower_{view_model_, run_view_, tabs_, results_type};
        MergeFollower merge_{view_model_, run_view_, tabs_, results_type};
        DownloadFollower download_follower_{view_model_, run_follower_, tabs_, processing_type};
        DownloaderTab downloads_{view_model_.downloader(), settings_.downloader, [this] {
            run_changed_ = true;
            glfwPostEmptyEvent();
        }};
        MergeChoice merge_choice_;
        bool merge_open_ = false; // the dialog
        ViewArea merge_area_;     // where it is; empty when closed
        PlaceExport to_export_; // the place whose save dialog opens
        Renderer renderer_;
        MovingSpacing moving_spacing_;
        float drawn_spacing_px_ = cloud_spacing_px;
        Eigen::Matrix4f drawn_from_ = Eigen::Matrix4f::Zero(); // the last frame's view
        double moved_at_ = -1.0;                               // when it last changed
        // the scene's clouds and trajectories as they are on the graphics card
        struct DrawnChunk
        {
            CloudBuffer buffer;
            std::uint64_t revision = 0;
        };
        // false: its surfaces are not all there yet
        std::vector<std::vector<std::unique_ptr<DrawnChunk>>> cloud_; // by session and chunk
        std::map<std::pair<std::size_t, std::uint64_t>, std::unique_ptr<DrawnChunk>> sections_; // by session and section id
        VertexBuffer trajectory_buffer_;
        VertexBuffer bad_buffer_;
        VertexBuffer passes_buffer_;
        VertexBuffer section_outer_, section_inner_, section_raised_;
        VertexBuffer lines_buffer_;

        FrameSchedule schedule_;
        fs::path log_file_; // the file the log goes to now
        std::map<std::uint64_t, PlaceMarks> marks_by_tab_; // the places to check and the marked sections, by Results tab
        // the shown Results tab's (tab 0's, of its empty result, with another tab in front)
        PlaceMarks &marks() { return marks_by_tab_[view_model_.results().selected()]; }
        SurfacePlacing placing_; // a spot or the rotation point being placed with the crosshair
        std::optional<bool> navigation_before_;         // while placing: ImGui's keyboard navigation before it
        TbbExecutor placing_threads_;                   // the crosshair's points sorted on all cores
        int frames_drawn_ = 0;
        bool busy_ = false; // a frame is being drawn or a file dialog is open
        enum class Dialog { None, Parameters, Recording, SavedResult, ExportPlace, Destination } dialog_ = Dialog::None;
    };

    App::App(GuiViewModel &view_model, GLFWwindow *window, std::atomic<bool> &run_changed, const fs::path &settings_file)
        : view_model_(view_model), window_(window), run_changed_(run_changed), settings_file_(settings_file),
          settings_(load_app_settings(settings_file, view_model.log())), saved_settings_(settings_)
    {
        log_panel_.set_height(settings_.log_height);
        follow_log_file(); // what was logged before is written at its start
        view_model_.set_analysis(settings_.analysis);
        view_model_.results().set_result_view(settings_.result_view);

        // every input asks for a frame; ImGui's own callbacks, installed after these, call them too
        glfwSetWindowUserPointer(window, this);
        glfwSetCursorPosCallback(window, [](GLFWwindow *w, double, double) { static_cast<App *>(glfwGetWindowUserPointer(w))->schedule_.input(); });
        glfwSetMouseButtonCallback(window, [](GLFWwindow *w, int, int, int) { static_cast<App *>(glfwGetWindowUserPointer(w))->schedule_.input(); });
        glfwSetScrollCallback(window, [](GLFWwindow *w, double, double) { static_cast<App *>(glfwGetWindowUserPointer(w))->schedule_.input(); });
        glfwSetKeyCallback(window, [](GLFWwindow *w, int, int, int, int) { static_cast<App *>(glfwGetWindowUserPointer(w))->schedule_.input(); });
        glfwSetCharCallback(window, [](GLFWwindow *w, unsigned int) { static_cast<App *>(glfwGetWindowUserPointer(w))->schedule_.input(); });
        glfwSetCursorEnterCallback(window, [](GLFWwindow *w, int) { static_cast<App *>(glfwGetWindowUserPointer(w))->schedule_.input(); });
        glfwSetWindowFocusCallback(window, [](GLFWwindow *w, int) { static_cast<App *>(glfwGetWindowUserPointer(w))->schedule_.input(); });
        // While the user resizes the window, Windows doesn't return to the frame loop: draw at once.
        glfwSetWindowRefreshCallback(window, [](GLFWwindow *w) {
            App &app = *static_cast<App *>(glfwGetWindowUserPointer(w));
            app.schedule_.request_frame();
            if (!app.busy_)
                app.draw_frame();
        });

        ImGui::CreateContext();
        ImGui::GetIO().ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
        ImGui::GetIO().IniFilename = nullptr; // the layout is fixed: no file in the working directory
        fonts_ = load_fonts();
        glfwGetWindowContentScale(window, &scale_, nullptr);
        // also when the window moves to another screen
        glfwSetWindowContentScaleCallback(window, [](GLFWwindow *w, float scale, float) {
            App &app = *static_cast<App *>(glfwGetWindowUserPointer(w));
            app.scale_ = scale;
            app.style_outdated_ = true;
            app.schedule_.input();
        });
        ImGui_ImplGlfw_InitForOpenGL(window, true);
        ImGui_ImplOpenGL3_Init("#version 330 core");
        own_window_buttons_ = hide_title_bar(
            window,
            [this](float x, float y) {
                const auto inside = [&](const ViewArea &a) { return x >= a.x && x < a.x + a.width && y >= a.y && y < a.y + a.height; };
                // the Settings window can lie over the toolbar, an open menu over the tabs: a press on it is its own
                return !inside(settings_window_area_) && !inside(merge_area_) && !over_open_menu(x, y) && std::any_of(std::begin(drag_areas_), std::end(drag_areas_), inside);
            },
            [this] {
                close_menus_ = true; // a press on the title bar closes an open menu, as one anywhere else does
                schedule_.input();
            });
    }

    // the session's log in the file the app settings name (the user, 2026-12-17); a new path moves it there
    void App::follow_log_file()
    {
        const fs::path file = log_file_path(settings_);
        if (file.empty() || file == log_file_)
            return;
        log_file_ = file;
        if (view_model_.write_log_to(file))
            log_info(view_model_.log()) << "dMapper " << dmapper_version() << ": this session's log in " << file.string();
        else
            log_warning(view_model_.log()) << "the log file " << file.string() << " cannot be written; the log stays in the window only";
    }

    void App::save_settings(bool now)
    {
        settings_.log_height = log_panel_.height();
        if (settings_ == saved_settings_)
            return;
        if (!now && glfwGetTime() < next_save_)
        {
            schedule_.request_frame_at(next_save_);
            return;
        }
        // one that can't be written isn't tried again until the next change
        save_app_settings(settings_file_, settings_, view_model_.log());
        saved_settings_ = settings_;
        next_save_ = glfwGetTime() + 1.0;
    }

    App::~App()
    {
        save_settings(true);
        // a list whose last save failed: one more try before the window goes
        for (auto &[tab, marks] : marks_by_tab_)
            marks.flush_save(run_view_.result_session(tab), view_model_.results().of(tab));
        ImGui_ImplOpenGL3_Shutdown();
        ImGui_ImplGlfw_Shutdown();
        ImGui::DestroyContext();
    }

    void App::run()
    {
        while (!glfwWindowShouldClose(window_))
        {
            if (run_changed_.exchange(false))
                schedule_.request_frame();

            if (glfwGetWindowAttrib(window_, GLFW_ICONIFIED))
            {
                // nothing is drawn, but the queue goes on: a run's end wakes this loop (run_changed)
                const bool more = follow_runs(false);
                if (closing_.tab()) // the countdown goes on too
                {
                    follow_tabs();
                    follow_closing();
                }
                if (more || closing_.tab())
                    glfwWaitEventsTimeout(0.05);
                else
                    glfwWaitEvents();
                continue;
            }

            bool held = false;
            for (const int button : {GLFW_MOUSE_BUTTON_LEFT, GLFW_MOUSE_BUTTON_RIGHT, GLFW_MOUSE_BUTTON_MIDDLE})
                held |= glfwGetMouseButton(window_, button) == GLFW_PRESS;
            const double due = schedule_.next_frame(view_model_.running(), held);
            const double wait = due - glfwGetTime();
            if (due == FrameSchedule::never)
                glfwWaitEvents();
            else if (wait > 0.0)
                glfwWaitEventsTimeout(wait);
            else
            {
                draw_frame();
                if (dialog_ != Dialog::None)
                    open_dialog();
                glfwPollEvents();
            }
        }
    }

    void App::draw_frame()
    {
        const double now = glfwGetTime();
        schedule_.frame_started(now);
        int width = 0, height = 0;
        glfwGetFramebufferSize(window_, &width, &height);
        if (width == 0 || height == 0)
            return;
        busy_ = true;
        frames_drawn_++;

        const Theme &colours = theme(options_.dark);
        begin_imgui_frame(colours);
        const FrameLayout layout = frame_layout(width, height);
        view_input_.pause_keys(settings_capturing_key());
        view_input_.handle(camera_, options_, layout.view, settings_.shortcuts);

        Request request;
        const bool was_dark = options_.dark;
        const Look look{colours, fonts_};
        follow_tabs();
        follow_closing();
        follow_merge(layout.view);
        downloads_.update(tabs_.has(downloader_tab_type), downloader_in_front());
        draw_panels(look, layout, request);
        const Eigen::Matrix4f map_to_clip = camera_.projection(layout.view.width, layout.view.height) * camera_.view();
        choose_spacing(map_to_clip); // before the crosshair, which waits for a full frame
        placing_frame(layout.view, map_to_clip);
        view_clicks(layout.view, map_to_clip);
        if (ImGui::IsPopupOpen(marks_menu_id))
        {
            const MarksMenuChoice choice = marks_menu_popup(marks().menu(run_view_.result_session()));
            if (choice.placing)
                start_placing(*choice.placing);
            if (choice.rotation_at_node)
                rotation_at_picked_node();
            apply_marks(choice.marks);
            ask_export(choice.marks); // the map's menu too (master review of bc66114a)
            PlaceMarks::density(choice.marks, run_view_.result_session(), view_model_.result());
        }
        go_to_place(request.places, layout.view);
        draw_view_overlays(look, layout, map_to_clip);
        modal_dialogs(look, request);
        request_timed_frames(now);
        for (auto &[tab, marks] : marks_by_tab_)
        {
            if (marks.retry_save(run_view_.result_session(tab), view_model_.results().of(tab), now))
                schedule_.request_frame_at(marks.retry_at());
            marks.follow_report(run_view_.result_session(tab), view_model_.results().of(tab));
        }
        act_on(request, was_dark);
        follow_log_file(); // a log file path changed in the Settings window
        save_settings(false);

        ImGui::Render();
        draw_map(layout.view, height);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        glfwSwapBuffers(window_);
        busy_ = false;
        window_requests(request);
    }

    void App::begin_imgui_frame(const Theme &colours)
    {
        if (style_outdated_)
        {
            apply_style(colours, scale_);
            style_outdated_ = false;
        }
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();
        if (close_menus_)
        {
            // only the menus: a modal (the settings editor, the rotation centre) stays, its edits too (branch review)
            if (!ImGui::GetTopMostPopupModal())
                ImGui::ClosePopupsOverWindow(nullptr, false);
            close_menus_ = false;
        }
    }

    App::FrameLayout App::frame_layout(int width, int height) const
    {
        FrameLayout l;
        l.width = static_cast<float>(width);
        l.height = static_cast<float>(height);
        l.panel = (run_panel_open_ && !downloader_in_front()) || preview_in_front() ? std::min(px(320.0f), l.width * 0.6f) : 0.0f;
        l.tools = px(54.0f);
        l.tabs = px(32.0f);
        l.type = std::min(px(170.0f), l.width * 0.3f);
        l.status = px(28.0f);
        const float top = l.tools + l.tabs;
        l.log = log_open_ ? std::min(px(log_panel_.height()), (l.height - top - l.status) * 0.6f) : 0.0f;
        l.view = {l.panel, top, std::max(l.width - l.panel, 1.0f), std::max(l.height - top - l.status - l.log, 1.0f)};
        return l;
    }

    void App::draw_left_panel(const Look &look, const FrameLayout &layout, Request &request)
    {
        const ViewArea area{0.0f, layout.tools + layout.tabs, layout.panel, layout.height - layout.tools - layout.tabs - layout.status};
        Session &places_session = run_view_.result_session();
        const bool result_shown = view_model_.result().shown_result().result != nullptr;
        PlacesView places = marks().view(places_session, result_shown, !view_model_.result().result_loading().empty());
        places.spot_detail_m = settings_.result_view.spot_detail_m;
        places.full_density = view_model_.result().full_density_state();
        places.exporting = view_model_.exporter().progress();
        places.reading_held = !view_model_.may_read();
        places.density = place_density(places_session, view_model_.result());
        places.card = [&](std::size_t k) -> const std::vector<CardLine> & {
            const auto shown = view_model_.result().shown_result();
            return marks().card(places_session, shown.result, shown.number, k);
        };
        if (run_panel_open_ && results_in_front())
            result_panel(look, area, view_model_, places_session, places, settings_.result_view, request);
        else if (run_panel_open_ && processing_in_front())
            run_panel(look, area, view_model_, settings_.shortcuts, request);
        else if (downloader_in_front())
            downloader_panel(look, layout.view, downloads_.form(), downloads_.view(), request);
        else if (preview_in_front()) // also with the panels closed: it holds Save
            merge_preview_panel(look, area, view_model_.merger().state(), merge_.names(), request);
        apply_marks(request.places);
        ask_export(request.places);
        PlaceMarks::density(request.places, places_session, view_model_.result());
        if (result_shown)
            PlaceMarks::ask_full_density(places_session, view_model_.result());
    }

    void App::draw_top(const Look &look, const FrameLayout &layout, Request &request)
    {
        tab_type_dropdown(look, {0.0f, 0.0f, layout.type, layout.tools}, tabs_, request);
        const float buttons = own_window_buttons_ ? px(138.0f) : 0.0f;
        const ToolbarState state{view_model_.running(), run_panel_open_, log_open_, merge_blocked(merge_.results_open()), processing_in_front()};
        drag_areas_[1] = toolbar(look, {layout.type, 0.0f, std::max(layout.width - layout.type - buttons, 1.0f), layout.tools}, camera_, options_,
                                 settings_.analysis, settings_.shortcuts, state, request);
        if (own_window_buttons_)
            window_buttons(look, {layout.width - buttons, 0.0f, buttons, layout.tools}, glfwGetWindowAttrib(window_, GLFW_MAXIMIZED) == GLFW_TRUE, request);
        drag_areas_[0] = tab_strip(look, {0.0f, layout.tools, layout.width, layout.tabs}, tabs_, request);
        if (const Tab *tab = closing_.tab() ? tabs_.find(*closing_.tab()) : nullptr)
            tab_closing_box(look, layout.view, closing_, tab->title, closing_.seconds_left(glfwGetTime()), request);
    }

    void App::draw_panels(const Look &look, const FrameLayout &layout, Request &request)
    {
        draw_left_panel(look, layout, request);
        draw_top(look, layout, request);
        settings_window_open_ = settings_window_open_ || request.app_settings;
        settings_window_area_ = settings_window(look, settings_window_open_, settings_);
        draw_merge(look, layout.view, request);
        view_model_.set_analysis(settings_.analysis);
        view_model_.results().set_result_view(settings_.result_view);
        const ViewArea log{layout.panel, layout.height - layout.status - layout.log, std::max(layout.width - layout.panel, 1.0f), layout.log};
        if (log_open_ && log_panel_.draw(look, log, view_model_.log_buffer()))
            schedule_.request_frame();
    }

    // the trajectory nodes within reach of a click, the nearest as its node
    void App::find_trajectory_nodes(ViewClick &click, const ViewArea &view, const Eigen::Matrix4f &map_to_clip)
    {
        if (!options_.trajectory)
            return;
        click.others = nodes_near(run_view_.scene(), map_to_clip, view.width, view.height, click.at, px(10.0f));
        if (click.others.empty())
            return;
        click.node = click.others.front();
        click.others.erase(click.others.begin());
    }

    void App::view_clicks(const ViewArea &view, const Eigen::Matrix4f &map_to_clip)
    {
        if (placing_clicks())
        {
            click_gate_.reset();
            return;
        }
        const std::optional<ViewClick> click = take_view_click(view, map_to_clip);
        if (click && click->menu)
            open_marks_menu(click->node); // the marks from the map (per-term-probes 10.4, the user 2026-12-16)
        else if (click)
            run_view_.pick(click->node);
    }

    std::optional<ViewClick> App::take_view_click(const ViewArea &view, const Eigen::Matrix4f &map_to_clip)
    {
        if (const std::optional<ViewClick> answered = click_gate_.take_answered())
            return answered;
        std::optional<ViewClick> click;
        if (const auto at = view_input_.take_click())
            click = ViewClick{*at, false, {}, {}};
        else if (const auto menu_at = view_input_.take_menu_click())
            click = ViewClick{*menu_at, true, {}, {}};
        if (!click)
            return std::nullopt;
        find_trajectory_nodes(*click, view, map_to_clip);
        return click_gate_.pass(*click, options_.hide_behind);
    }

    // the waiting click loses its trajectory node if a surface drawn in this frame covers it
    void App::answer_click()
    {
        const auto covered = [this](const NodePick &node) {
            const Session &session = run_view_.scene().sessions[node.session];
            if (static_cast<std::size_t>(node.node) >= session.nodes().size())
                return true; // gone since the click: a waiting run started in this tab
            return renderer_.covered(session.placement * session.nodes()[node.node].position);
        };
        if (click_gate_.answer(covered))
            schedule_.request_frame();
    }

    void App::placing_frame(const ViewArea &view, const Eigen::Matrix4f &map_to_clip)
    {
        if (!placing_.active())
            return;
        const std::shared_ptr<const SavedResult> result = view_model_.result().shown_result().result;
        if (!result)
        {
            end_placing(); // the result went (another opened)
            return;
        }
        if (!placing_keys())
            return;
        const ImGuiIO &io = ImGui::GetIO();
        const Eigen::Vector2f at(io.MousePos.x - view.x, io.MousePos.y - view.y);
        std::optional<Eigen::Vector2f> cursor;
        if (!io.WantCaptureMouse && at.x() >= 0.0f && at.y() >= 0.0f && at.x() < view.width && at.y() < view.height)
            cursor = at;
        const Scene &scene = run_view_.scene();
        const CubeView thinned(map_to_clip, view.height, drawn_spacing_px_);
        const PlacingFrame frame{&scene, drawn_cloud(), map_to_clip, view.width, view.height,
                                 cursor, !camera_.in_transition() && !ImGui::IsAnyMouseDown() && drawn_spacing_px_ == cloud_spacing_px, surface_rule_for(result->cloud_grids_m, thinned)};
        if (placing_.update(frame, placing_threads_))
            schedule_.request_frame(); // the points are sorted once the view stands still
    }

    bool App::placing_keys()
    {
        const ImGuiIO &io = ImGui::GetIO();
        if (!placing_.active() || io.WantTextInput)
            return placing_.active();
        if (ImGui::IsKeyPressed(ImGuiKey_Escape, false))
        {
            end_placing();
            return false;
        }
        if (ImGui::IsKeyPressed(ImGuiKey_Tab, false))
            io.KeyShift ? placing_.previous_surface() : placing_.next_surface();
        return true;
    }

    // while placing, a click places and a right click cancels; true when the clicks were the crosshair's
    bool App::placing_clicks()
    {
        if (!placing_.active())
            return false;
        if (view_input_.take_click())
            if (const std::optional<Placed> p = placing_.place())
            {
                end_placing();
                placed(*p);
            }
        if (view_input_.take_menu_click())
            end_placing();
        schedule_.request_frame();
        return true;
    }

    void App::placed(const Placed &p)
    {
        if (p.purpose == PlacingFor::RotationPoint)
        {
            camera_.pivot_at(p.hit.position);
            return;
        }
        PlaceRequest request;
        request.add_spot = spot_at(p.hit, run_view_.scene(), run_view_.result_session());
        if (!request.add_spot)
            return;
        request.add_spot->merging = p.purpose == PlacingFor::MergingSpot;
        marks().set_spot_near_m(settings_.result_view.spot_near_m);
        apply_marks(request);
    }

    void App::rotation_at_picked_node()
    {
        const Scene &scene = run_view_.scene();
        const Session *session = scene.picked_session();
        if (!session || scene.pick->node >= session->nodes().size())
            return;
        camera_.pivot_at(session->placement * session->nodes()[scene.pick->node].position);
        schedule_.request_frame();
    }

    void App::start_placing(PlacingFor purpose)
    {
        ImGuiIO &io = ImGui::GetIO();
        if (!navigation_before_)
            navigation_before_ = (io.ConfigFlags & ImGuiConfigFlags_NavEnableKeyboard) != 0;
        io.ConfigFlags &= ~ImGuiConfigFlags_NavEnableKeyboard;
        placing_.start(purpose);
        schedule_.request_frame();
    }

    void App::end_placing()
    {
        if (navigation_before_ && *navigation_before_)
            ImGui::GetIO().ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
        navigation_before_.reset();
        placing_.cancel();
        schedule_.request_frame();
    }

    // a right click on a node of the shown result's trajectory picks it and opens the menu of its marks; one with no node
    // under the cursor opens the menu that starts the crosshair (per-term-probes 10.4, design D35; 10.4b, D36)
    void App::open_marks_menu(const std::optional<NodePick> &node)
    {
        if (!view_model_.result().shown_result().result)
            return;
        const Scene &scene = run_view_.scene();
        Session &shown = run_view_.result_session();
        if (node)
        {
            if (&scene.sessions[node->session] != &shown)
                return;
            run_view_.pick(node);
            marks().open_menu(node->node);
        }
        else
            marks().open_cloud_menu();
        ImGui::OpenPopup(marks_menu_id);
        schedule_.request_frame();
    }

    void App::apply_marks(PlaceRequest request)
    {
        request.undo = request.undo || view_input_.take(Action::UndoMark);
        request.redo = request.redo || view_input_.take(Action::RedoMark);
        Session &session = run_view_.result_session();
        const Scene &scene = run_view_.scene();
        const std::optional<std::size_t> picked = scene.picked_session() == &session ? std::optional<std::size_t>(scene.pick->node) : std::nullopt;
        if (marks().apply(request, session, picked, view_model_.result()))
            schedule_.request_frame();
    }

    // a click in the list moves the view there (per-term-probes 10.3)
    void App::go_to_place(const PlaceRequest &request, const ViewArea &view)
    {
        Session &shown = run_view_.result_session();
        if (request.go_to_pass)
        {
            constexpr double around_s = 0.5; // a short pass may lie between two nodes
            Eigen::Vector3f centre;
            float radius = 0.0f;
            if (locate_range(shown, request.go_to_pass->from_s - around_s, request.go_to_pass->to_s + around_s, centre, radius))
            {
                camera_.go_to(shown.placement * centre, view.width, view.height);
                schedule_.request_frame();
            }
            return;
        }
        if (!request.go_to_place || *request.go_to_place >= shown.places.size())
            return;
        marks().go_to(*request.go_to_place, shown, view_model_.result());
        const ScenePlace &place = shown.places[*request.go_to_place];
        camera_.go_to(shown.placement * place.centre, view.width, view.height);
        schedule_.request_frame();
    }

    void App::draw_view_overlays(const Look &look, const FrameLayout &layout, const Eigen::Matrix4f &map_to_clip)
    {
        const Scene &scene = run_view_.scene();
        if (options_.trajectory)
            draw_marks(look, layout.view, map_to_clip);
        const std::optional<NodeFacts> picked = picked_node_card(look, layout.view, map_to_clip);
        placing_crosshair(look, layout.view, map_to_clip, placing_);
        status_bar(look, {0.0f, layout.height - layout.status, layout.width, layout.status}, view_model_, scene.points(), picked ? &*picked : nullptr);
        if (downloader_in_front()) // its panel lies over the view
            return;
        draw_legends(look, layout.view);
        if (options_.view_cube)
        {
            view_cube(look, layout.view, camera_);
            if (camera_.orthographic())
                scale_bar(look, layout.view, camera_);
        }
    }

    void App::draw_marks(const Look &look, const ViewArea &view, const Eigen::Matrix4f &map_to_clip)
    {
        const Session &shown = run_view_.front_session();
        place_markers(look, view, map_to_clip, shown, marks().selected(),
                      {settings_.result_view.place_marker_colour, settings_.result_view.section_colour, !options_.hide_behind, hidden_places_});
        // a section being marked (10.4): its first node stays marked while the last is picked
        const std::optional<std::size_t> from = marks().section_from();
        if (from && *from < shown.nodes().size())
            if (const auto at = pixel_of(shown.placement * shown.nodes()[*from].position, map_to_clip, view.width, view.height))
                node_marker(look, view, *at);
    }

    std::optional<NodeFacts> App::picked_node_card(const Look &look, const ViewArea &view, const Eigen::Matrix4f &map_to_clip)
    {
        const Scene &scene = run_view_.scene();
        const Session *session = options_.trajectory ? scene.picked_session() : nullptr;
        if (!session)
            return std::nullopt;
        const TrajectoryNode &node = scene.picked_node();
        const NodeFacts facts = node_facts(*session, node);
        if (view_input_.take(Action::RotateAroundPickedNode))
            camera_.pivot_at(session->placement * node.position);
        if (const auto at = pixel_of(session->placement * node.position, map_to_clip, view.width, view.height))
            node_marker(look, view, *at);
        node_card(look, view, facts);
        return facts;
    }

    void App::draw_legends(const Look &look, const ViewArea &view)
    {
        const Scene &scene = run_view_.scene();
        if (run_view_.front_session().one_colour) // the preview's panel names the two clouds with their colours
            return;
        float legends = view.y + view.height - px(16.0f); // the next one's lower end
        if (options_.point_cloud && scene.points() > 0)
        {
            const ColourMode mode = scene.shown_mode(options_.colour_mode);
            legends = colour_legend(look, view, legends, mode, scene.range(mode)) - px(8.0f);
        }
        if (options_.trajectory && !run_view_.front_session().nodes().empty())
            window_legend(look, view, legends, run_view_.front_session());
    }

    void App::modal_dialogs(const Look &look, const Request &request)
    {
        rotation_center_dialog(camera_, view_input_.take(Action::RotationPointDialog));
        view_input_.take(Action::RotateAroundPickedNode); // without a picked node: nothing
        settings_editor_.draw(look, view_model_, request.edit_settings);
    }

    void App::request_timed_frames(double now)
    {
        if (camera_.in_transition()) // started by a button, or by the cube
            schedule_.request_frame();
        // a result being opened: its progress is in the run panel only (the user, 2026-12-16), whose time and blinking bar
        // need a frame every half second
        if (!view_model_.result().loading_progress().step.empty())
            schedule_.request_frame_at(glfwGetTime() + 0.5);
        if (view_input_.scroll_hint_shown())
        {
            scroll_hint();
            schedule_.request_frame_at(now + 1.0);
        }
    }

    void App::rebuild_overview()
    {
        const std::string folder = view_model_.result().shown_result_folder();
        if (folder.empty())
            return;
        marks().leave(run_view_.result_session(), view_model_.result()); // the places are read again with the overview
        view_model_.results().set_result_view(settings_.result_view); // the values just set, before the open reads them
        view_model_.results().ask(view_model_.results().selected(), folder);
    }

    void App::act_on(const Request &request, bool was_dark)
    {
        choose_dialog(request);
        if (request.rebuild_overview && view_model_.may_read())
            rebuild_overview();
        if (request.start)
            start_run();
        if (request.leave_queue)
            view_model_.leave_queue();
        if (request.open_result)
            open_result();
        act_on_tabs(request);
        act_on_merge(request);
        downloads_.act(request.downloads);
        if (request.toggle_run_panel)
            run_panel_open_ = !run_panel_open_;
        if (request.toggle_log)
            log_open_ = !log_open_;
        if (options_.dark != was_dark)
        {
            style_outdated_ = true;
            schedule_.request_frame();
        }
    }

    // a file dialog asked for, opened after the frame: for a Processing tab's setup unless its run goes or waits, for a
    // Results tab always (a result asked for during a run is read after it)
    void App::choose_dialog(const Request &request)
    {
        if (request.downloads.pick_destination)
            dialog_ = Dialog::Destination;
        const bool load_recording = view_input_.take(Action::LoadRecording) || request.load_recording; // taken in any case
        if (results_in_front())
        {
            if (request.open_saved_result)
                dialog_ = Dialog::SavedResult;
            return;
        }
        if (view_model_.busy() || !processing_in_front())
            return;
        if (request.load_parameters)
            dialog_ = Dialog::Parameters;
        if (load_recording)
            dialog_ = Dialog::Recording;
    }

    void App::window_requests(const Request &request)
    {
        if (request.minimize)
            glfwIconifyWindow(window_);
        if (request.maximize && glfwGetWindowAttrib(window_, GLFW_MAXIMIZED))
            glfwRestoreWindow(window_);
        else if (request.maximize)
            glfwMaximizeWindow(window_);
        if (request.close)
            glfwSetWindowShouldClose(window_, GLFW_TRUE);
    }

    // the axes, and the current run's point cloud preview and trajectory, with a cross at its last pose
    void App::draw_map(const ViewArea &area, int window_height)
    {
        const Theme &colours = theme(options_.dark);
        const auto rgb = [](const Colour &c) { return Eigen::Vector3f(c.r, c.g, c.b); };
        renderer_.begin(static_cast<int>(area.x), static_cast<int>(static_cast<float>(window_height) - area.y - area.height), static_cast<int>(area.width),
                        static_cast<int>(area.height), rgb(colours.view), camera_.view(), camera_.projection(area.width, area.height));
        std::vector<Vertex> lines = map_axes();

        if (follow_runs(true))
            schedule_.request_frame();
        run_view_.cut_clouds(placing_threads_);

        const Scene &scene = run_view_.scene();
        // the marked sections are drawn with the main cloud hidden too (10.4d: a section looked at alone)
        const bool sections_shown = std::any_of(scene.sessions.begin(), scene.sessions.end(), [](const Session &s) { return s.shown && s.section_points() > 0; });
        if ((options_.point_cloud && scene.points() > 0) || sections_shown)
            draw_clouds(scene, area);
        else if (scene.points() == 0) // an empty tab in front: what a closed tab held leaves the graphics card
        {
            upload_chunks(scene);
            upload_sections(scene);
        }
        follow_red_cross(scene);
        grab_under_mouse();
        // before the trajectory is drawn: seen at a slant its own points would cover each other
        answer_click();
        hide_marks();
        if (options_.trajectory && options_.hide_behind)
            draw_section_lines(area);

        if (options_.trajectory)
            for (const Session &session : scene.sessions)
                draw_trajectory(session, lines);

        lines_buffer_.set(lines);
        renderer_.draw_lines(lines_buffer_);
        lines_buffer_.set(rotation_cross());
        renderer_.draw_lines(lines_buffer_, true); // never hidden (the user, 2026-12-19)
    }

    // a session's trajectory, coloured by its windows' state, with a cross at its last pose
    void App::draw_trajectory(const Session &session, std::vector<Vertex> &lines)
    {
        if (!session.shown || session.nodes().empty())
            return;
        const Theme &colours = theme(options_.dark);
        const auto rgb = [](const Colour &c) { return Eigen::Vector3f(c.r, c.g, c.b); };
        if (session.one_colour)
        {
            std::vector<Vertex> nodes;
            for (const TrajectoryNode &node : session.nodes())
                nodes.push_back({node.position, rgb(*session.one_colour)});
            trajectory_buffer_.set(nodes);
            renderer_.draw_points(trajectory_buffer_, 3.0f, session.placement);
            return;
        }
        const std::optional<ColouredSpot> spot = &session == &run_view_.result_session() ? marks().coloured_spot(session, colours) : std::nullopt;
        std::vector<Vertex> trajectory, bad, passes;
        trajectory.reserve(session.nodes().size());
        for (const TrajectoryNode &node : session.nodes())
        {
            if (const Colour *of_pass = spot ? spot->of_walk(node.time_s) : nullptr)
            {
                passes.push_back({node.position, rgb(*of_pass)});
                continue;
            }
            const WindowState state = window_state(session.window(node.window));
            trajectory.push_back({node.position, rgb(window_colour(colours, state))});
            if (state == WindowState::Bad)
                bad.push_back(trajectory.back());
        }
        trajectory_buffer_.set(trajectory);
        renderer_.draw_points(trajectory_buffer_, 3.0f, session.placement);
        // larger: a single window is short
        bad_buffer_.set(bad);
        renderer_.draw_points(bad_buffer_, 7.0f, session.placement);
        passes_buffer_.set(passes); // where a spot's passes were measured from (10.5b): short too
        renderer_.draw_points(passes_buffer_, 7.0f, session.placement);
        const Eigen::Vector3f last = session.placement * session.nodes().back().position;
        for (int axis = 0; axis < 3; axis++)
            for (const float end : {-1.0f, 1.0f})
                lines.push_back({last + end * Eigen::Vector3f::Unit(axis), rgb(colours.error)});
    }

    void App::grab_under_mouse()
    {
        const auto at = view_input_.take_grab();
        if (!at || camera_.orthographic())
            return;
        const std::optional<float> depth = renderer_.depth_at(*at);
        camera_.grab(depth ? std::optional(Camera::distance_of_depth(*depth)) : std::nullopt);
    }

    void App::follow_red_cross(const Scene &scene)
    {
        if (scene.sessions.empty())
            return;
        LivePivotFrame frame;
        frame.live = view_model_.running();
        frame.held = view_input_.dragging() || camera_.in_transition();
        const Session &session = run_view_.front_session(); // the run's last pose, while its tab is in front
        frame.live = frame.live && processing_in_front() && view_model_.run_here();
        if (frame.live && !session.nodes().empty())
            frame.red_cross = session.placement * session.nodes().back().position;
        frame.rotation_center = camera_.pose().rotation_center;
        if (const auto point = live_pivot(frame))
            camera_.pivot_at(*point);
    }

    void App::draw_clouds(const Scene &scene, const ViewArea &area)
    {
        // the uploads before the card's timer starts: a frame that uploads is not slower per point drawn (master review)
        upload_chunks(scene);
        upload_sections(scene);
        const Eigen::Matrix4f map_to_clip = camera_.projection(area.width, area.height) * camera_.view();
        const ColourMode mode = scene.shown_mode(options_.colour_mode);
        renderer_.begin_cloud(mode, scene.range(mode), options_.edge_shading, {options_.hide_behind, options_.hide_gap_m, options_.hide_margin_m, CloudHiding{}.least_reach_px * drawn_spacing_px_,
                               options_.hide_behind && options_.fill_surfaces});
        const std::optional<ColouredSpot> spot = marks().coloured_spot(run_view_.result_session(), theme(options_.dark));
        const auto of_the_spot = [&](const DrawnPart &part) {
            return spot && part.section && &scene.sessions[part.session] == &run_view_.result_session() && spot->colours(part.section->id);
        };
        CloudRuns runs;
        for_each_drawn_run(scene, drawn_cloud(), map_to_clip, area.height, [&](const DrawnPart &part) {
            runs.clear();
            for (const PointRun &run : part.runs)
                runs.add(run.first, run.count);
            const DrawnChunk &drawn = part.section ? *sections_.at({part.session, part.section->id}) : *cloud_[part.session][part.chunk];
            const bool by_pass = of_the_spot(part);
            if (const std::optional<Colour> &one = scene.sessions[part.session].one_colour)
                renderer_.colour_by_pass({}, {*one});
            else
                renderer_.colour_by_pass(by_pass ? spot->borders : std::vector<float>(), by_pass ? spot->pass_colours : std::vector<Colour>());
            renderer_.draw_cloud(drawn.buffer, scene.sessions[part.session].placement, options_.point_size_px, runs);
        });
        renderer_.end_cloud(drawn_spacing_px_);
    }

    void App::choose_spacing(const Eigen::Matrix4f &map_to_clip)
    {
        constexpr double rest_s = 0.2; // a pause in a drag shorter than this is no rest: the density would flicker
        while (const auto timing = renderer_.take_cloud_timing())
            moving_spacing_.measured(timing->ms, timing->spacing_px);
        const double now = glfwGetTime();
        if (map_to_clip != drawn_from_)
            moved_at_ = now;
        drawn_from_ = map_to_clip;
        const bool moving = now - moved_at_ < rest_s;
        drawn_spacing_px_ = moving ? moving_spacing_.px() : cloud_spacing_px;
        if (moving && drawn_spacing_px_ > cloud_spacing_px)
            schedule_.request_frame_at(moved_at_ + rest_s); // the full frame once the view rests
    }

    bool App::on_card(const Scene &scene, std::size_t session) const
    {
        return scene.sessions[session].shown || run_view_.shown_before() == session;
    }

    void App::upload_chunks(const Scene &scene)
    {
        cloud_.resize(scene.sessions.size());
        for (std::size_t n = 0; n < scene.sessions.size(); n++)
        {
            const Session &session = scene.sessions[n];
            if (!on_card(scene, n))
            {
                cloud_[n].clear();
                continue;
            }
            cloud_[n].resize(session.cloud().size());
            for (std::size_t k = 0; session.shown && k < session.cloud().size(); k++)
            {
                std::unique_ptr<DrawnChunk> &drawn = cloud_[n][k];
                if (!drawn)
                    drawn = std::make_unique<DrawnChunk>();
                if (drawn->revision == session.cloud()[k].revision)
                    continue;
                if (!drawn->buffer.set(session.cloud()[k].points))
                    log_error(view_model_.log()) << "result view: the graphics card has no memory for " << session.cloud()[k].points.size()
                                                 << " points of the cloud; that part is not drawn";
                drawn->revision = session.cloud()[k].revision;
            }
        }
    }

    // the marked sections at full density: uploaded whole once, a buffer per section; a section gone from the scene gives its buffer up
    void App::upload_sections(const Scene &scene)
    {
        for (auto it = sections_.begin(); it != sections_.end();)
        {
            const std::size_t n = it->first.first;
            const bool kept = n < scene.sessions.size() && on_card(scene, n) && std::any_of(scene.sessions[n].sections().begin(), scene.sessions[n].sections().end(),
                                                                       [&](const SectionCloud &s) { return s.id == it->first.second && s.shown; });
            it = kept ? std::next(it) : sections_.erase(it);
        }
        for (std::size_t n = 0; n < scene.sessions.size(); n++)
            for (const SectionCloud &section : scene.sessions[n].sections())
            {
                if (!section.shown || !scene.sessions[n].shown)
                    continue; // hidden, or of another tab: not sent to the graphics card (10.4d)
                std::unique_ptr<DrawnChunk> &buffer = sections_[{n, section.id}];
                if (!buffer)
                {
                    buffer = std::make_unique<DrawnChunk>();
                    if (!buffer->buffer.set(section.points))
                        log_error(view_model_.log()) << "result view: the graphics card has no memory for a marked section's " << section.points.size()
                                                     << " points; it is not drawn (unload or hide other sections, then hide and show this one)";
                }
            }
    }
    // the map's axes from its origin, and a cross at the rotation centre
    std::vector<Vertex> App::map_axes() const
    {
        if (!options_.map_axes && !ImGui::GetIO().KeyCtrl)
            return {};
        const Theme &colours = theme(options_.dark);
        std::vector<Vertex> lines;
        for (int axis = 0; axis < 3; axis++)
        {
            const Eigen::Vector3f colour(colours.axis[axis].r, colours.axis[axis].g, colours.axis[axis].b);
            lines.push_back({Eigen::Vector3f::Zero(), colour});
            lines.push_back({Eigen::Vector3f::Unit(axis) * 100.0f, colour});
        }
        return lines;
    }

    // the current rotation point, shown with the axes
    std::vector<Vertex> App::rotation_cross() const
    {
        if (!options_.map_axes && !ImGui::GetIO().KeyCtrl)
            return {};
        const Colour &text = theme(options_.dark).overlay_text;
        const Eigen::Vector3f &centre = camera_.pose().rotation_center;
        std::vector<Vertex> lines;
        for (int axis = 0; axis < 3; axis++)
            for (const float end : {-1.0f, 1.0f})
                lines.push_back({centre + end * Eigen::Vector3f::Unit(axis), Eigen::Vector3f(text.r, text.g, text.b)});
        return lines;
    }

    // which places' numbers a surface covers in this frame; the next frame draws the others (10.6p)
    void App::hide_marks()
    {
        constexpr float clear_m = 0.15f; // a spot lies on its surface, which must not hide it
        std::vector<bool> hidden;
        if (options_.trajectory && options_.hide_behind)
            hidden = hidden_places(run_view_.front_session(), [this](const Eigen::Vector3f &place) {
                return renderer_.covered(towards_eye(place, camera_.view(), camera_.orthographic(), clear_m));
            });
        if (hidden == hidden_places_)
            return;
        hidden_places_ = std::move(hidden);
        schedule_.request_frame();
    }

    // the marked sections' lines in the map, hidden behind surfaces; without the hiding place_markers draws them
    void App::draw_section_lines(const ViewArea &area)
    {
        const Session &session = run_view_.front_session();
        const std::array<float, 3> &c = settings_.result_view.section_colour;
        const Eigen::Matrix4f map_to_clip = camera_.projection(area.width, area.height) * camera_.view();
        std::vector<Vertex> outer, inner, raised;
        for (const ScenePlace &place : session.places)
        {
            if (!place.end_time_s || !place.located)
                continue;
            for (const Eigen::Vector3f &at : section_line(session, place, map_to_clip, area.width, area.height, px(2.0f)))
            {
                outer.push_back({at, Eigen::Vector3f(248.0f, 246.0f, 242.0f) / 255.0f});
                inner.push_back({at, Eigen::Vector3f(c[0], c[1], c[2])});
                raised.push_back({towards_eye(at, camera_.view(), camera_.orthographic(), 0.02f), Eigen::Vector3f::Zero()});
            }
        }
        if (outer.empty())
            return;
        section_outer_.set(outer);
        section_inner_.set(inner);
        section_raised_.set(raised);
        renderer_.draw_outlined(section_outer_, px(7.0f), section_inner_, px(4.0f), section_raised_);
    }

    void App::open_dialog()
    {
        busy_ = true;
        if (dialog_ == Dialog::Parameters)
            load_parameters_file();
        else if (dialog_ == Dialog::SavedResult)
            pick_saved_result();
        else if (dialog_ == Dialog::ExportPlace)
            save_exported_place();
        else if (dialog_ == Dialog::Destination)
            pick_destination();
        else
            pick_recording();
        dialog_ = Dialog::None;
        busy_ = false;
        // what the user did to the window meanwhile doesn't count
        ImGui::GetIO().ClearEventsQueue();
        schedule_.input();
    }

    // the run panel's Load: the built-in defaults overlaid by a TOML file
    void App::load_parameters_file()
    {
        const auto files = mandeye::fd::OpenFileDialog("Load parameters file", mandeye::fd::Toml_filter);
        if (!files.empty())
            view_model_.load_parameters(files[0]);
    }

    // the recording to process; starting it is an action of its own
    void App::pick_recording()
    {
        const std::string folder = mandeye::fd::SelectFolder("Select recording folder (lidar*.laz + imu*.csv)");
        if (!folder.empty())
            view_model_.pick_recording(folder);
    }

    // a saved result into the view (per-term-probes 10.2): read on the view-model's loader thread, shown when read
    void App::pick_saved_result()
    {
        const std::string folder = mandeye::fd::SelectFolder("Open a saved result (a lio_result_<n> or the CLI's output folder)");
        if (folder.empty())
            return;
        const std::uint64_t tab = tabs_.front().id;
        // open in another tab: that one, not twice (two tabs would write the same list of places)
        if (const Tab *open = tabs_.find_folder(results_type, folder); open && open->id != tab)
        {
            tabs_.bring_to_front(open->id);
            switch_from(tab);
            return;
        }
        marks().leave(run_view_.result_session(), view_model_.result()); // a save still pending gets its last try (master review of 8a6793d2)
        view_model_.results().ask(tab, folder);
    }

    void App::pick_destination()
    {
        const std::string folder = mandeye::fd::SelectFolder("Copy the scans from dLidar into");
        if (!folder.empty())
            downloads_.form().destination = folder;
    }

    void App::ask_export(const PlaceRequest &request)
    {
        if (!request.export_place)
            return;
        // for a frame after another result was read the list is still the old one's: its place and the new folder
        // must not meet (master review of bc66114a)
        // (the folder read first: a result read in between then has another number than the list)
        const std::string folder = view_model_.result().shown_result_folder();
        const auto shown = view_model_.result().shown_result();
        if (!shown.result || shown.number != run_view_.result_session().result_number)
            return;
        const auto place = export_of(run_view_.result_session(), *request.export_place, settings_.result_view.spot_detail_m, folder);
        if (!place)
            return;
        to_export_ = *place;
        dialog_ = Dialog::ExportPlace;
    }

    // where a place's points go (10.6h), then written by the exporter's thread
    void App::save_exported_place()
    {
        const std::u8string proposed = to_export_.file.u8string();
        const std::vector<fs::path> waiting = view_model_.exporter().files(); // before the dialog: one may be finished while it is open
        const fs::path typed = mandeye::fd::SaveFileDialog("Export " + to_export_.name, mandeye::fd::LAS_LAZ_filter, "", std::string(proposed.begin(), proposed.end()));
        if (typed.empty())
            return;
        to_export_.file = export_file_for(typed, waiting);
        if (to_export_.file.filename() != typed.filename())
        {
            const std::u8string name = to_export_.file.filename().u8string();
            log_info(view_model_.log()) << "result view: " << to_export_.name << " is exported as " << std::string(name.begin(), name.end());
        }
        view_model_.exporter().start(to_export_);
    }

    void App::act_on_tabs(const Request &request)
    {
        const std::uint64_t from = tabs_.front().id;
        if (request.tab_type)
            tabs_.choose_type(*request.tab_type);
        if (request.tab_add)
            tabs_.add();
        if (request.tab_front)
            tabs_.bring_to_front(*request.tab_front);
        switch_from(from);
        if (request.tab_close)
            close_tab(*request.tab_close);
        if (request.keep_tab)
            closing_.keep();
    }

    void App::switch_from(std::uint64_t from)
    {
        if (tabs_.front().id == from)
            return;
        tab_views_[from] = TabView{camera_, options_.colour_mode, run_view_.scene().pick};
        restore_front_view();
    }

    void App::restore_front_view()
    {
        end_placing(); // the crosshair was over the other tab's points
        hidden_places_.clear();
        show_front_tab();
        const auto kept = tab_views_.find(tabs_.front().id);
        if (kept != tab_views_.end())
        {
            camera_ = kept->second.camera;
            options_.colour_mode = kept->second.colour;
            run_view_.pick(kept->second.pick);
            tab_views_.erase(kept);
        }
        else
            run_view_.pick(std::nullopt);
        schedule_.request_frame();
    }

    // the panels and the view work on the contents of the tab in front
    void App::show_front_tab()
    {
        const std::uint64_t tab = tabs_.front().id;
        if (results_in_front())
        {
            view_model_.results().select(tab);
            run_view_.show_result(tab);
            return;
        }
        view_model_.results().select(0);
        if (preview_in_front())
        {
            merge_.show();
            return;
        }
        view_model_.select_setup(tab);
        run_view_.show_run(tab);
    }

    void App::drop_contents(std::uint64_t id)
    {
        merge_.tab_closed(id);
        if (const auto marks = marks_by_tab_.find(id); marks != marks_by_tab_.end())
        {
            // its notes are already saved; one still pending gets its last try
            marks->second.leave(run_view_.result_session(id), view_model_.results().of(id));
            marks_by_tab_.erase(marks);
        }
        view_model_.results().close(id);
        view_model_.close_setup(id);
        run_view_.close(id);
        tab_views_.erase(id);
    }

    void App::close_tab(std::uint64_t id)
    {
        const bool was_front = tabs_.front().id == id;
        if (const Tab *tab = tabs_.find(id); tab && tab->busy)
            closing_.ask(id, glfwGetTime());
        if (!tabs_.close(id)) // its run goes
            return;
        drop_contents(id);
        if (was_front)
            restore_front_view();
        schedule_.request_frame();
    }

    // a tab whose run goes, being closed: at the countdown's end the run is stopped, then the tab goes
    void App::follow_closing()
    {
        const std::optional<std::uint64_t> id = closing_.tab();
        if (!id)
            return;
        const double now = glfwGetTime();
        const Tab *tab = tabs_.find(*id);
        switch (closing_.step(now, tab && tab->busy))
        {
        case TabClosing::Step::StopRun:
            view_model_.cancel_run();
            break;
        case TabClosing::Step::Close:
            close_tab(*id);
            break;
        case TabClosing::Step::Nothing:
            break;
        }
        if (closing_.tab() && !closing_.stopping())
            schedule_.request_frame_at(closing_.next_change(now));
    }

    void App::follow_tabs()
    {
        for (const Tab &tab : tabs_.tabs())
        {
            if (tab.type == MergeFollower::preview_type)
                continue;
            const bool processing = tab.type == processing_type;
            tabs_.set_busy(tab.id, processing && run_follower_.run_to_take() && view_model_.run_tab() == tab.id);
            const bool downloads = tab.type == downloader_tab_type;
            const std::string holds = downloads ? downloads_.holds() : processing ? view_model_.recording_of(tab.id) : view_model_.results().folder(tab.id);
            if (tab.key != holds)
                tabs_.fill(tab.id, holds, short_name(holds));
        }
        show_front_tab();
    }

    void App::draw_merge(const Look &look, const ViewArea &view, Request &request)
    {
        merge_open_ = merge_open_ || request.merge_dialog;
        if (merge_open_)
            merge_area_ = merge_dialog(look, merge_open_, merge_choice_, merge_.clouds(), view_model_.merger().state(), request);
        else
            merge_area_ = {};
        if (!request.look_at)
            return;
        camera_.go_to(*request.look_at, view.width, view.height);
        schedule_.request_frame();
    }

    void App::act_on_merge(const Request &request)
    {
        const std::uint64_t from = tabs_.front().id;
        if (request.merge)
            merge_.start(request.merge->ask, request.merge->tabs);
        if (request.save_merge)
            merge_.save();
        if (request.discard_merge)
            merge_.discard();
        switch_from(from);
    }

    void App::follow_merge(const ViewArea &view)
    {
        const std::uint64_t from = tabs_.front().id;
        const bool fitted = merge_.update();
        switch_from(from);
        if (!fitted)
            return;
        merge_open_ = false; // the preview's panel takes over
        const cloud_merge::SpotPairs pairs = view_model_.merger().state().ask.pairs;
        camera_.go_to((0.5 * (pairs[0].first + pairs[1].first)).cast<float>(), view.width, view.height);
    }

    void App::start_run()
    {
        // the opened results stay in their own tabs, with their places (design D38: a run's start touches no Results tab)
        run_follower_.start();
        schedule_.request_frame();
    }

    bool App::follow_runs(bool visible)
    {
        const std::uint64_t from = tabs_.front().id;
        if (download_follower_.update())
            show_front_tab();
        const bool more = run_follower_.update(visible);
        switch_from(from);
        if (!keep_awake_.set(view_model_.must_stay_awake()))
            log_warning(view_model_.log()) << "Windows can't be kept awake: the PC may go to sleep before the scans are done";
        return more;
    }

    // the last result's folder, in Windows Explorer
    void App::open_result() const
    {
        const RunStatus status = view_model_.status();
        if (!status.summary)
            return;
#ifdef _WIN32
        ShellExecuteW(nullptr, L"open", fs::path(status.summary->folder).wstring().c_str(), nullptr, nullptr, SW_SHOWNORMAL);
#endif
    }

    // the window, with its OpenGL context current; nullptr if there is no OpenGL 3.3
    GLFWwindow *open_window()
    {
        if (!glfwInit())
            return nullptr;
        glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
        glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
        glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
        glfwWindowHint(GLFW_SCALE_TO_MONITOR, GLFW_TRUE); // of the screen's own pixel size, as its text
        GLFWwindow *window = glfwCreateWindow(1280, 800, window_title.c_str(), nullptr, nullptr);
        if (!window)
            return nullptr;
        float scale = 1.0f;
        glfwGetWindowContentScale(window, &scale, nullptr);
        glfwSetWindowSizeLimits(window, static_cast<int>(960 * scale), static_cast<int>(540 * scale), GLFW_DONT_CARE, GLFW_DONT_CARE);
        glfwMakeContextCurrent(window);
        if (!gladLoadGL(glfwGetProcAddress))
            return nullptr;
        glfwSwapInterval(1);
        return window;
    }
}

int run_gui()
{
    GLFWwindow *window = open_window();
    if (!window)
    {
        const char *reason = nullptr;
        glfwGetError(&reason);
        const std::string message_info = std::string("dMapper's window needs OpenGL 3.3, which this computer doesn't offer") +
                                         (reason ? std::string(" (") + reason + ")" : "") +
                                         ".\nThe command line works without it:\ndMapper-cmd <input_folder> <params.toml> <output_folder>";
        std::cerr << message_info << std::endl;
        pfd::message("dMapper", message_info, pfd::choice::ok, pfd::icon::error).result();
        return 1;
    }

    // The view-model and the flag its callback sets outlive this function whenever a run may still be going: the run's
    // thread works on them, and closing the window doesn't wait for it. The program ends here (std::exit) instead of
    // taking them down under it; an error out of the window during a run leaves them too (the threading check of
    // 2026-12-17: it destroyed the view-model under the run, a crash instead of the message).
    struct Lasting
    {
        std::atomic<bool> run_changed{false};
        GuiViewModel view_model{[this] {
            run_changed = true;
            glfwPostEmptyEvent(); // wakes the frame loop
        }};
    };
    auto lasting = std::make_unique<Lasting>();
    GuiViewModel &view_model = lasting->view_model;
    // GUI defaults: default_settings.toml next to the exe, independent of the working directory
    view_model.load_default_parameters(exe_folder() / "default_settings.toml");

    try
    {
        App app(view_model, window, lasting->run_changed, app_settings_file());
        app.run();
        log_info(view_model.log()) << "window closed after " << app.frames_drawn() << " frames";
    }
    catch (...)
    {
        // the App is gone, and the window's callbacks still point to it: no window is left while the caller's message is shown
        glfwDestroyWindow(window);
        if (view_model.running())
            lasting.release(); // the run's thread still uses it: never destroyed
        throw;
    }
    glfwDestroyWindow(window);
    view_model.exporter().close();
    view_model.merger().close();
    view_model.downloader().close();
    view_model.clear_point_store();
    std::exit(0);
}
