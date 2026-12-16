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

#include "file_dialogs.h"
#include "full_density.h"
#include "frame_schedule.h"
#include "gui_view_model.h"
#include "panels/log_panel.h"
#include "panels/panels.h"
#include "panels/settings_editor.h"
#include "picking.h"
#include "renderer.h"
#include "run_view.h"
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
#include <vector>

namespace fs = std::filesystem;

namespace
{
    const std::string window_title = "dMapper v " + dmapper_version_short();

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
        void draw_frame();
        // what differs from the file; now: also within a second of the last time
        void save_settings(bool now);
        // in the view's area
        void draw_map(const ViewArea &area, int window_height);
        // the shown sessions' point clouds
        void draw_clouds(const Scene &scene);
        std::vector<Vertex> map_axes() const;
        // the file dialogs: they handle the window's messages while they are open, so never within a frame
        void open_dialog();
        void load_parameters_file();
        void pick_recording();
        void pick_saved_result();
        // the places to check changed in the list (per-term-probes 10.3b): applied to the session and saved with the result
        void apply_place_changes(const Request &request, Session &session);
        void start_run();
        void open_result() const;

        GuiViewModel &view_model_;
        GLFWwindow *window_;
        std::atomic<bool> &run_changed_;

        Camera camera_;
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
        Renderer renderer_;
        // the scene's clouds and trajectories as they are on the graphics card
        struct DrawnChunk
        {
            CloudBuffer buffer;
            std::uint64_t revision = 0;
            // the overview's points by coarser level, most kept first: at[l] of them are those of level l
            std::array<std::size_t, coarser_grid_levels + 1> at{};
        };
        std::vector<std::vector<std::unique_ptr<DrawnChunk>>> cloud_; // by session and chunk
        std::map<std::pair<std::size_t, std::uint64_t>, std::unique_ptr<DrawnChunk>> sections_; // by session and section id
        VertexBuffer trajectory_buffer_;
        VertexBuffer bad_buffer_;
        VertexBuffer lines_buffer_;

        FrameSchedule schedule_;
        std::optional<std::size_t> selected_place_; // the place to check last clicked in the list
        std::string places_save_error_;             // why the places list was not saved; empty: saved
        std::optional<std::size_t> section_from_;   // a section being marked (10.4): its first node in the shown session
        std::size_t menu_node_ = 0;                 // the node the marks menu was opened on
        int frames_drawn_ = 0;
        bool busy_ = false; // a frame is being drawn or a file dialog is open
        enum class Dialog { None, Parameters, Recording, SavedResult } dialog_ = Dialog::None;
    };

    App::App(GuiViewModel &view_model, GLFWwindow *window, std::atomic<bool> &run_changed, const fs::path &settings_file)
        : view_model_(view_model), window_(window), run_changed_(run_changed), settings_file_(settings_file),
          settings_(load_app_settings(settings_file, view_model.log())), saved_settings_(settings_)
    {
        log_panel_.set_height(settings_.log_height);
        view_model_.set_analysis(settings_.analysis);
        view_model_.set_result_view(settings_.result_view);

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
                // the Settings window can lie over the toolbar: a press on it is its own (branch review)
                return !inside(settings_window_area_) && std::any_of(std::begin(drag_areas_), std::end(drag_areas_), inside);
            },
            [this] {
                close_menus_ = true; // a press on the title bar closes an open menu, as one anywhere else does
                schedule_.input();
            });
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

            bool held = false;
            for (const int button : {GLFW_MOUSE_BUTTON_LEFT, GLFW_MOUSE_BUTTON_RIGHT, GLFW_MOUSE_BUTTON_MIDDLE})
                held |= glfwGetMouseButton(window_, button) == GLFW_PRESS;
            const double due = glfwGetWindowAttrib(window_, GLFW_ICONIFIED) ? FrameSchedule::never
                                                                           : schedule_.next_frame(view_model_.running(), held);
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

        // the layout: the run panel on the left, the toolbar above the view, the log panel and the status bar below
        const float w = static_cast<float>(width), h = static_cast<float>(height);
        const float panel = run_panel_open_ ? std::min(px(320.0f), w * 0.6f) : 0.0f, tools = px(54.0f), status = px(28.0f);
        const float log = log_open_ ? std::min(px(log_panel_.height()), (h - tools - status) * 0.6f) : 0.0f;
        const ViewArea view{panel, tools, std::max(w - panel, 1.0f), std::max(h - tools - status - log, 1.0f)};

        view_input_.pause_keys(settings_capturing_key());
        view_input_.handle(camera_, options_, view, settings_.shortcuts);

        Request request;
        const bool dark = options_.dark;
        const Look look{colours, fonts_};
        // the places to check as notes (per-term-probes 10.3b): what the list needs beside the session
        Session &places_session = run_view_.shown_session();
        PlacesView places_view;
        places_view.result_shown = view_model_.shown_result().result != nullptr;
        places_view.node_picked = run_view_.scene().picked_session() == &places_session;
        places_view.found_missing = missing_found_places(places_session);
        places_view.save_error = places_save_error_;
        if (section_from_ && *section_from_ >= places_session.nodes().size())
            section_from_.reset(); // another result
        if (section_from_)
            places_view.section_from_s = places_session.nodes()[*section_from_].time_s;
        places_view.section_end_ok = section_from_ && places_view.node_picked && run_view_.scene().pick->node != *section_from_;
        if (run_panel_open_)
            run_panel(look, {0.0f, 0.0f, panel, h - status}, view_model_, settings_.shortcuts, places_session, places_view, selected_place_, request);
        apply_place_changes(request, places_session);
        // the full density of every marked section of the shown result, asked for once: a new mark, and the saved ones
        // when the result opens (design D28; the user, 2026-12-16)
        if (places_view.result_shown)
            for (ScenePlace &p : places_session.places)
                if (p.end_time_s && p.time_s && !p.full_density_asked)
                {
                    p.full_density_asked = true;
                    p.full_density = view_model_.load_section(*p.time_s, *p.end_time_s);
                }
        const float buttons = own_window_buttons_ ? px(138.0f) : 0.0f;
        drag_areas_[0] = {0.0f, 0.0f, panel, px(36.0f)};
        drag_areas_[1] = toolbar(look, {panel, 0.0f, std::max(w - panel - buttons, 1.0f), tools}, camera_, options_, settings_.analysis, settings_.shortcuts, view_model_.running(),
                                 run_panel_open_, log_open_, request);
        settings_window_open_ = settings_window_open_ || request.app_settings;
        settings_window_area_ = settings_window(look, settings_window_open_, settings_, view_model_.running());
        view_model_.set_analysis(settings_.analysis);
        view_model_.set_result_view(settings_.result_view);
        if (own_window_buttons_)
            window_buttons(look, {w - buttons, 0.0f, buttons, tools}, glfwGetWindowAttrib(window_, GLFW_MAXIMIZED) == GLFW_TRUE, request);
        if (log_open_ && log_panel_.draw(look, {panel, h - status - log, std::max(w - panel, 1.0f), log}, view_model_.log_buffer()))
            schedule_.request_frame();
        const Scene &scene = run_view_.scene();
        const Eigen::Matrix4f map_to_clip = camera_.projection(view.width, view.height) * camera_.view();
        if (const auto click = view_input_.take_click())
            run_view_.pick(options_.trajectory ? pick_node(scene, map_to_clip, view.width, view.height, *click, px(10.0f)) : std::nullopt);
        // the marks from the map (per-term-probes 10.4, the user 2026-12-16): a right click on a node of the shown result's
        // trajectory picks it and opens the menu of its marks
        if (const auto at = view_input_.take_menu_click())
        {
            const std::optional<NodePick> node = options_.trajectory ? pick_node(scene, map_to_clip, view.width, view.height, *at, px(10.0f)) : std::nullopt;
            if (node && places_view.result_shown && &scene.sessions[node->session] == &places_session)
            {
                run_view_.pick(node);
                menu_node_ = node->node;
                ImGui::OpenPopup("##marks");
                schedule_.request_frame();
            }
        }
        if (ImGui::BeginPopup("##marks"))
        {
            Request marks;
            if (!section_from_)
            {
                if (ImGui::MenuItem("Mark a place here"))
                    marks.add_place = true;
                if (ImGui::MenuItem("Start a section here"))
                    marks.start_section = true;
            }
            else
            {
                if (ImGui::MenuItem("End the section here", nullptr, false, menu_node_ != *section_from_))
                    marks.end_section = true;
                if (ImGui::MenuItem("Cancel the section"))
                    marks.cancel_section = true;
            }
            if (const std::optional<std::size_t> section = section_at_node(places_session, menu_node_))
            {
                ImGui::Separator();
                if (ImGui::MenuItem(("Delete section " + std::to_string(*section + 1)).c_str()))
                    marks.delete_place = section;
            }
            ImGui::EndPopup();
            apply_place_changes(marks, places_session);
        }
        // the places to check (per-term-probes 10.3): a click in the list moves the view there
        const Session &shown = scene.sessions.front();
        if (selected_place_ && *selected_place_ >= shown.places.size())
            selected_place_.reset(); // another result
        if (request.go_to_place && *request.go_to_place < shown.places.size())
        {
            const ScenePlace &place = shown.places[*request.go_to_place];
            selected_place_ = request.go_to_place;
            camera_.focus(shown.placement * place.centre, std::max(3.0f * place.radius_m, 20.0f));
            schedule_.request_frame();
        }
        if (options_.trajectory)
        {
            place_markers(look, view, map_to_clip, shown, selected_place_, settings_.result_view.place_marker_colour, settings_.result_view.section_colour);
            // a section being marked (10.4): its first node stays marked while the last is picked
            if (section_from_ && *section_from_ < shown.nodes().size())
                if (const auto at = pixel_of(shown.placement * shown.nodes()[*section_from_].position, map_to_clip, view.width, view.height))
                    node_marker(look, view, *at);
        }
        // the rotation point (the user, 2026-12-15): Ctrl + the right or middle button on the trajectory node nearest the
        // cursor, else on the ground under it
        if (const auto at = view_input_.take_rotation_click())
        {
            const std::optional<NodePick> node = options_.trajectory ? pick_node(scene, map_to_clip, view.width, view.height, *at, px(10.0f)) : std::nullopt;
            camera_.set_rotation_center(node ? Eigen::Vector3f(scene.sessions[node->session].placement * scene.sessions[node->session].nodes()[node->node].position)
                                             : camera_.ground_point(at->x(), at->y(), view.width, view.height));
        }
        std::optional<NodeFacts> picked;
        if (const Session *session = options_.trajectory ? scene.picked_session() : nullptr)
        {
            const TrajectoryNode &node = scene.picked_node();
            picked = node_facts(*session, node);
            if (view_input_.take(Action::RotateAroundPickedNode))
                camera_.set_rotation_center(session->placement * node.position);
            if (const auto at = pixel_of(session->placement * node.position, map_to_clip, view.width, view.height))
                node_marker(look, view, *at);
            node_card(look, view, *picked);
        }
        status_bar(look, {0.0f, h - status, w, status}, view_model_, scene.points(), picked ? &*picked : nullptr);
        float legends = view.y + view.height - px(16.0f); // the next one's lower end
        if (options_.point_cloud && scene.points() > 0)
            legends = colour_legend(look, view, legends, options_.colour_mode, scene.range(options_.colour_mode)) - px(8.0f);
        if (options_.trajectory && options_.trajectory_by_window && !scene.sessions.front().nodes().empty())
            window_legend(look, view, legends, scene.sessions.front());
        if (options_.view_cube)
        {
            view_cube(look, view, camera_);
            if (camera_.orthographic())
                scale_bar(look, view, camera_);
        }
        if (camera_.in_transition()) // started by a button, or by the cube
            schedule_.request_frame();
        // a result being opened: its progress is in the run panel only (the user, 2026-12-16), whose time and blinking bar
        // need a frame every half second
        if (!view_model_.loading_progress().step.empty())
            schedule_.request_frame_at(glfwGetTime() + 0.5);
        rotation_center_dialog(camera_, view_input_.take(Action::RotationPointDialog));
        view_input_.take(Action::RotateAroundPickedNode); // without a picked node: nothing
        settings_editor_.draw(look, view_model_, request.edit_settings);
        if (view_input_.scroll_hint_shown())
        {
            scroll_hint();
            schedule_.request_frame_at(now + 1.0);
        }

        if (view_input_.take(Action::LoadRecording))
            request.load_recording = true;
        if (request.load_parameters && !view_model_.running())
            dialog_ = Dialog::Parameters;
        if (request.load_recording && !view_model_.running())
            dialog_ = Dialog::Recording;
        if (request.open_saved_result && !view_model_.running())
            dialog_ = Dialog::SavedResult;
        if (request.start)
            start_run();
        if (request.open_result)
            open_result();
        if (request.toggle_run_panel)
            run_panel_open_ = !run_panel_open_;
        if (request.toggle_log)
            log_open_ = !log_open_;
        if (options_.dark != dark)
        {
            style_outdated_ = true;
            schedule_.request_frame();
        }

        save_settings(false);

        ImGui::Render();
        draw_map(view, height);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        glfwSwapBuffers(window_);
        busy_ = false;

        if (request.minimize)
            glfwIconifyWindow(window_);
        if (request.maximize)
        {
            if (glfwGetWindowAttrib(window_, GLFW_MAXIMIZED))
                glfwRestoreWindow(window_);
            else
                glfwMaximizeWindow(window_);
        }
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

        // the run's data is not drawn while it is loaded: the worker thread is still growing its vectors
        if (!(view_model_.running() && view_model_.progress().stage() == RunStage::Loading))
        {
            if (run_view_.update(view_model_))
                schedule_.request_frame();

            const Scene &scene = run_view_.scene();
            if (options_.point_cloud && scene.points() > 0)
                draw_clouds(scene);

            for (const Session &session : scene.sessions)
            {
                if (!options_.trajectory || !session.shown || session.nodes().empty())
                    continue;
                std::vector<Vertex> trajectory, bad;
                trajectory.reserve(session.nodes().size());
                for (const TrajectoryNode &node : session.nodes())
                {
                    const WindowState state = window_state(session.window(node.window));
                    trajectory.push_back({node.position, rgb(options_.trajectory_by_window ? window_colour(colours, state) : colours.trajectory)});
                    if (options_.trajectory_by_window && state == WindowState::Bad)
                        bad.push_back(trajectory.back());
                }
                trajectory_buffer_.set(trajectory);
                renderer_.draw_points(trajectory_buffer_, 3.0f, session.placement);
                // larger: a single window is short
                bad_buffer_.set(bad);
                renderer_.draw_points(bad_buffer_, 7.0f, session.placement);
                const Eigen::Vector3f last = session.placement * session.nodes().back().position;
                for (int axis = 0; axis < 3; axis++)
                    for (const float end : {-1.0f, 1.0f})
                        lines.push_back({last + end * Eigen::Vector3f::Unit(axis), rgb(colours.error)});
            }
        }

        lines_buffer_.set(lines);
        renderer_.draw_lines(lines_buffer_);
    }

    void App::draw_clouds(const Scene &scene)
    {
        renderer_.begin_cloud(options_.colour_mode, scene.range(options_.colour_mode), options_.edge_shading);
        cloud_.resize(scene.sessions.size());
        for (std::size_t n = 0; n < scene.sessions.size(); n++)
        {
            const Session &session = scene.sessions[n];
            cloud_[n].resize(session.cloud().size());
            for (std::size_t k = 0; session.shown && k < session.cloud().size(); k++)
            {
                const CloudChunk &chunk = session.cloud()[k];
                std::unique_ptr<DrawnChunk> &drawn = cloud_[n][k];
                if (!drawn)
                    drawn = std::make_unique<DrawnChunk>();
                if (drawn->revision != chunk.revision)
                {
                    // in the order of their coarser level, most kept first, so a level is the buffer's start
                    std::vector<CloudPoint> ordered = chunk.points;
                    std::stable_sort(ordered.begin(), ordered.end(), [](const CloudPoint &a, const CloudPoint &b) { return a.coarser > b.coarser; });
                    for (int l = 0; l <= coarser_grid_levels; l++)
                        drawn->at[static_cast<std::size_t>(l)] = static_cast<std::size_t>(
                            std::count_if(ordered.begin(), ordered.end(), [&](const CloudPoint &p) { return p.coarser >= l; }));
                    drawn->buffer.set(ordered);
                    drawn->revision = chunk.revision;
                }
            }
        }
        // while marked sections are loaded, the overview on a coarser grid (the user, 2026-12-15, option 2), so that it
        // and the sections draw within a frame's 33 ms
        std::array<std::size_t, coarser_grid_levels + 1> shown_at{};
        std::size_t section_points = 0;
        for (std::size_t n = 0; n < scene.sessions.size(); n++)
            if (scene.sessions[n].shown)
            {
                section_points += scene.sessions[n].section_points();
                for (std::size_t k = 0; k < scene.sessions[n].cloud().size(); k++)
                    for (std::size_t l = 0; l < shown_at.size(); l++)
                        shown_at[l] += cloud_[n][k]->at[l];
            }
        const std::size_t level = static_cast<std::size_t>(overview_level(shown_at, section_points, options_.point_size_px));
        for (std::size_t n = 0; n < scene.sessions.size(); n++)
            for (std::size_t k = 0; scene.sessions[n].shown && k < scene.sessions[n].cloud().size(); k++)
                renderer_.draw_cloud(cloud_[n][k]->buffer, scene.sessions[n].placement, options_.point_size_px,
                                     static_cast<int>(cloud_[n][k]->at[level]));
        // the marked sections at full density, whole in every frame (the user, 2026-12-15: nothing disappears while the
        // view moves); uploaded once, a buffer per section
        for (auto it = sections_.begin(); it != sections_.end();)
        {
            const std::size_t n = it->first.first;
            const bool kept = n < scene.sessions.size() &&
                              std::any_of(scene.sessions[n].sections().begin(), scene.sessions[n].sections().end(),
                                          [&](const SectionCloud &s) { return s.id == it->first.second; });
            it = kept ? std::next(it) : sections_.erase(it);
        }
        for (std::size_t n = 0; n < scene.sessions.size(); n++)
        {
            const Session &session = scene.sessions[n];
            for (const SectionCloud &section : session.sections())
            {
                std::unique_ptr<DrawnChunk> &buffer = sections_[{n, section.id}];
                if (!buffer)
                {
                    buffer = std::make_unique<DrawnChunk>();
                    buffer->buffer.set(section.points);
                }
                if (session.shown)
                    renderer_.draw_cloud(buffer->buffer, session.placement, options_.point_size_px);
            }
        }
        renderer_.end_cloud();
    }

    // the map's axes from its origin, and a cross at the rotation centre
    std::vector<Vertex> App::map_axes() const
    {
        if (!options_.map_axes && !ImGui::GetIO().KeyCtrl)
            return {};
        const Theme &colours = theme(options_.dark);
        const auto rgb = [](const Colour &c) { return Eigen::Vector3f(c.r, c.g, c.b); };
        std::vector<Vertex> lines;
        const Eigen::Vector3f &center = camera_.pose().rotation_center;
        for (int axis = 0; axis < 3; axis++)
        {
            const Eigen::Vector3f direction = Eigen::Vector3f::Unit(axis);
            lines.push_back({center - direction, rgb(colours.overlay_text)});
            lines.push_back({center + direction, rgb(colours.overlay_text)});
            lines.push_back({Eigen::Vector3f::Zero(), rgb(colours.axis[axis])});
            lines.push_back({direction * 100.0f, rgb(colours.axis[axis])});
        }
        return lines;
    }

    void App::open_dialog()
    {
        busy_ = true;
        if (dialog_ == Dialog::Parameters)
            load_parameters_file();
        else if (dialog_ == Dialog::SavedResult)
            pick_saved_result();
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
        const auto files = mandeye::fd::OpenFileDialog("Load parameters file", mandeye::fd::Toml_filter, false);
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
        if (!folder.empty())
        {
            places_save_error_.clear();
            section_from_.reset();
            view_model_.open_result(folder);
        }
    }

    void App::apply_place_changes(const Request &request, Session &session)
    {
        bool changed = request.places_changed;
        if (request.delete_place && *request.delete_place < session.places.size())
        {
            const std::size_t k = *request.delete_place;
            view_model_.drop_section(session.places[k].full_density); // its full density goes with it
            session.places.erase(session.places.begin() + static_cast<std::ptrdiff_t>(k));
            if (selected_place_ && *selected_place_ == k)
                selected_place_.reset();
            else if (selected_place_ && *selected_place_ > k)
                *selected_place_ -= 1;
            changed = true;
        }
        if (request.add_place && run_view_.scene().picked_session() == &session)
        {
            const std::size_t node = run_view_.scene().pick->node;
            if (add_place_at(session, node, "Place at " + clock_text(session.nodes()[node].time_s)))
            {
                selected_place_ = session.places.size() - 1;
                changed = true;
            }
        }
        if (request.restore_found_places && restore_found_places(session) > 0)
            changed = true;
        // a section (10.4): its first node kept until its last is picked
        const bool picked_here = run_view_.scene().picked_session() == &session;
        if (request.start_section && picked_here)
            section_from_ = run_view_.scene().pick->node;
        if (request.cancel_section)
            section_from_.reset();
        if (request.end_section && section_from_ && picked_here)
        {
            const std::size_t a = std::min(*section_from_, run_view_.scene().pick->node), b = std::max(*section_from_, run_view_.scene().pick->node);
            if (add_section(session, a, b, "Section " + clock_text(session.nodes()[a].time_s) + " to " + clock_text(session.nodes()[b].time_s)))
            {
                selected_place_ = session.places.size() - 1;
                section_from_.reset();
                changed = true;
            }
        }
        if (request.start_section || request.cancel_section)
            schedule_.request_frame();
        if (!changed)
            return;
        places_save_error_ = view_model_.save_place_notes(place_notes_of(session));
        schedule_.request_frame();
    }

    void App::start_run()
    {
        if (view_model_.start_run())
            run_view_.clear(view_model_.recording());
        schedule_.request_frame();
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

    std::atomic<bool> run_changed{false};
    GuiViewModel view_model([&run_changed] {
        run_changed = true;
        glfwPostEmptyEvent(); // wakes the frame loop
    });
    // GUI defaults: default_settings.toml next to the exe, independent of the working directory
    view_model.load_default_parameters(exe_folder() / "default_settings.toml");

    {
        App app(view_model, window, run_changed, app_settings_file());
        app.run();
        log_info(view_model.log()) << "window closed after " << app.frames_drawn() << " frames";
    }
    glfwDestroyWindow(window);
    view_model.clear_point_store();
    // Closing the window doesn't wait for a run: its thread may still be working on the view-model, so the program ends
    // here instead of taking the view-model down under it.
    std::exit(0);
}
