// dMapper: LiDAR + IMU mapping. Computes the trajectory and point cloud of a recording folder
// (lidar*.laz + imu*.csv) and saves them as a result folder (session.mjs, trajectories, LAZ point clouds).
// This file: the GUI's window, its frame loop, the Start menu and the progress window.

#include "app.h"

// before glad, which would define APIENTRY on its own; without the min and max macros
#ifdef _WIN32
#define NOMINMAX
#include <windows.h>
#endif

#include "file_dialogs.h"
#include "format_time.h"
#include "frame_schedule.h"
#include "gui_view_model.h"
#include "renderer.h"
#include "run_view.h"
#include "viewer.h"

#include <dmapper_version.h>
#include <glad/gl.h>
#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
#include <portable-file-dialogs.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <iostream>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace
{
    const std::string window_title = "dMapper v " + dmapper_version_short();

    // what a run reports, shown as message boxes (on the run's worker thread)
    class MessageBoxNotifier : public RunNotifier
    {
    public:
        // tells the user and closes the program
        void load_failed(const std::string &folder) override
        {
            std::string message_info = "Problem with loading data from folder '" + folder + "' (Pease check if folder exists). Program will close once You click OK!!!";
            std::cout << message_info << std::endl;
            [[maybe_unused]]
            pfd::message message(
                "Information",
                message_info.c_str(),
                pfd::choice::ok, pfd::icon::info);
            message.result();

            exit(1);
        }

        // tells the user; the program stays open (nothing was saved)
        void run_refused(const std::string &reason) override
        {
            const std::string message_info = "The run was not started, the loaded parameters refuse it:\n" + reason;
            std::cout << message_info << std::endl;
            [[maybe_unused]]
            pfd::message message(
                "Parameters refused",
                message_info.c_str(),
                pfd::choice::ok, pfd::icon::error);
        }
        void run_failed(const std::string &reason) override
        {
            const std::string message_info = "The run stopped with an error and nothing was saved:\n" + reason;
            std::cout << message_info << std::endl;
            [[maybe_unused]]
            pfd::message message(
                "Error",
                message_info.c_str(),
                pfd::choice::ok, pfd::icon::error);
            message.result();
        }

        void run_saved(const std::string &working_directory, double trajectory_length_m, double elapsed_seconds) override
        {
            std::ostringstream oss;
            oss << "Data saved to folder:\n'" << working_directory << "\\lio_result_*'\n"
                << "Calculated trajectory length: "
                << std::fixed << std::setprecision(1) << trajectory_length_m << "[m]\n"
                << "Elapsed time: " << formatTime(elapsed_seconds).c_str();

            [[maybe_unused]]
            pfd::message message(
                "Information",
                oss.str(),
                pfd::choice::ok, pfd::icon::info);
            message.result();
        }
    };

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

    // file name of a parameter source for display ("built-in defaults" stays as it is)
    std::string parameters_label(const std::string &source)
    {
        const fs::path p(source);
        return p.has_filename() && p.has_parent_path() ? p.filename().string() : source;
    }

    // the time of day in so many seconds
    std::string format_completion_time(double remaining_seconds)
    {
        const auto completion = std::chrono::system_clock::now() + std::chrono::seconds(static_cast<long long>(remaining_seconds));
        const std::time_t time = std::chrono::system_clock::to_time_t(completion);

        std::tm local;
#ifdef _WIN32
        localtime_s(&local, &time);
#else
        localtime_r(&time, &local);
#endif

        char text[32];
        strftime(text, sizeof(text), "%H:%M", &local);
        return text;
    }

    // The window's content and its frame loop. The window must be open, with its OpenGL context current.
    class App
    {
    public:
        // run_changed is set by the run's worker thread when there is something new to show
        App(GuiViewModel &view_model, GLFWwindow *window, std::atomic<bool> &run_changed);
        ~App();

        // until the user closes the window
        void run();
        int frames_drawn() const { return frames_drawn_; }

    private:
        void draw_frame();
        void start_menu();
        void progress_window();
        void draw_map(int width, int height);
        // the file dialogs: they handle the window's messages while they are open, so never within a frame
        void open_dialog();
        void load_parameters_file();
        void load_recording();
        void apply_background();

        GuiViewModel &view_model_;
        GLFWwindow *window_;
        std::atomic<bool> &run_changed_;

        Viewer viewer_;
        RunView run_view_;
        Renderer renderer_;
        VertexBuffer cloud_buffer_;
        VertexBuffer trajectory_buffer_;
        VertexBuffer lines_buffer_;
        std::size_t cloud_drawn_ = 0; // the revision in cloud_buffer_
        std::optional<double> cloud_drawn_time_;

        FrameSchedule schedule_;
        int frames_drawn_ = 0;
        bool busy_ = false; // a frame is being drawn or a file dialog is open
        enum class Dialog { None, Parameters, Recording } dialog_ = Dialog::None;
    };

    App::App(GuiViewModel &view_model, GLFWwindow *window, std::atomic<bool> &run_changed)
        : view_model_(view_model), window_(window), run_changed_(run_changed)
    {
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
        ImGui::StyleColorsDark();
        float scale = 1.0f;
        glfwGetWindowContentScale(window, &scale, nullptr);
        ImGui::GetStyle().ScaleAllSizes(scale);
        ImGui::GetStyle().FontScaleDpi = scale;
        ImGui_ImplGlfw_InitForOpenGL(window, true);
        ImGui_ImplOpenGL3_Init("#version 330 core");

        apply_background();
    }

    App::~App()
    {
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

        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        const bool running = view_model_.running();
        viewer_.handle_input();
        if (viewer_.camera.in_transition())
            schedule_.request_frame();

        if (!running)
        {
            if (ImGui::GetIO().KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_O, false))
                dialog_ = Dialog::Recording;
            if (ImGui::BeginMainMenuBar())
            {
                start_menu();
                viewer_.view_menu();
                viewer_.camera_menu();
                ImGui::EndMainMenuBar();
            }
        }
        else
            progress_window();

        viewer_.rotation_center_dialog();
        if (viewer_.show_compass)
            viewer_.draw_compass();
        if (viewer_.scroll_hint_shown())
            schedule_.request_frame_at(now + 1.0);

        ImGui::Render();
        draw_map(width, height);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        glfwSwapBuffers(window_);
        busy_ = false;
    }

    // the axes, and the current run's point cloud preview and trajectory, with a cross at its last pose
    void App::draw_map(int width, int height)
    {
        const double now = glfwGetTime();
        const float w = static_cast<float>(width), h = static_cast<float>(height);
        renderer_.begin(width, height, viewer_.background, viewer_.camera.projection(w, h) * viewer_.camera.view());
        std::vector<Vertex> lines = viewer_.axes();

        // the run's data is not drawn while it is loaded: the worker thread is still growing its vectors
        if (!(view_model_.running() && view_model_.progress().stage() == RunStage::Loading))
        {
            if (run_view_.update(view_model_))
                schedule_.request_frame();

            // the growing cloud goes to the graphics card at most once per second
            if (run_view_.cloud().revision() != cloud_drawn_)
            {
                if (!cloud_drawn_time_ || now - *cloud_drawn_time_ >= 1.0)
                {
                    cloud_buffer_.set(run_view_.cloud().vertices());
                    cloud_drawn_ = run_view_.cloud().revision();
                    cloud_drawn_time_ = now;
                }
                else
                    schedule_.request_frame_at(*cloud_drawn_time_ + 1.0);
            }
            if (viewer_.show_point_cloud)
                renderer_.draw_points(cloud_buffer_, 2.0f);

            const std::vector<Vertex> &trajectory = run_view_.trajectory().vertices();
            if (viewer_.show_trajectory && !trajectory.empty())
            {
                trajectory_buffer_.set(trajectory);
                renderer_.draw_points(trajectory_buffer_, 3.0f);
                for (int axis = 0; axis < 3; axis++)
                    for (const float end : {-1.0f, 1.0f})
                        lines.push_back({trajectory.back().position + end * Eigen::Vector3f::Unit(axis), Eigen::Vector3f(1.0f, 0.0f, 0.0f)});
            }
        }

        lines_buffer_.set(lines);
        renderer_.draw_lines(lines_buffer_);
    }

    void App::start_menu()
    {
        if (!ImGui::BeginMenu("Start"))
            return;
        if (ImGui::MenuItem("1. Load parameters..."))
            dialog_ = Dialog::Parameters;
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Load processing settings from a TOML file (the only way to change them)");

        if (ImGui::MenuItem("2. Load data and process...", "Ctrl+O"))
            dialog_ = Dialog::Recording;
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Select the folder with the IMU *.csv and LiDAR *.laz files; it is loaded, processed and saved to lio_result_*");

        ImGui::Separator();
        ImGui::BeginDisabled();
        ImGui::MenuItem(("Parameters: " + parameters_label(view_model_.active_parameters())).c_str());
        ImGui::EndDisabled();
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
            ImGui::SetTooltip("%s", view_model_.active_parameters().c_str());

        ImGui::EndMenu();
    }

    void App::progress_window()
    {
        ImGui::Begin("Progress", nullptr, ImGuiWindowFlags_AlwaysAutoResize);

        GuiProgress &gui_progress = view_model_.progress();
        ImGui::Text("Working directory:\n'%s'", view_model_.working_directory().c_str());
        ImGui::Text("Parameters: %s", parameters_label(view_model_.run_parameters()).c_str());
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", view_model_.run_parameters().c_str());

        const double elapsed_seconds = view_model_.elapsed_seconds();
        const RunStage stage = gui_progress.stage();

        char time_info[512];
        if (stage == RunStage::Odometry)
        {
            // percentage and estimate for the odometry only: the remaining time is extrapolated from this stage
            const float progress = gui_progress.fraction();
            char progress_text[256];
            snprintf(progress_text, sizeof(progress_text), "%s: %.1f%%", run_stage_name(stage), progress * 100.0f);
            if (progress > 0.01f && progress < 1.0f)
            {
                const double stage_seconds = gui_progress.stage_seconds();
                const double remaining_seconds = stage_seconds / progress - stage_seconds;
                snprintf(time_info, sizeof(time_info),
                         "Elapsed: %s | Remaining: %s | Estimated finish: ~%s",
                         formatTime(elapsed_seconds).c_str(),
                         formatTime(remaining_seconds).c_str(),
                         format_completion_time(remaining_seconds).c_str());
            }
            else
            {
                snprintf(time_info, sizeof(time_info),
                         "Elapsed: %s | Calculating completion time...",
                         formatTime(elapsed_seconds).c_str());
            }
            ImGui::ProgressBar(progress, ImVec2(-1.0f, 0.0f), progress_text);
        }
        else
        {
            ImGui::Text("%s...", run_stage_name(stage));
            snprintf(time_info, sizeof(time_info), "Elapsed: %s", formatTime(elapsed_seconds).c_str());
        }
        ImGui::Text("%s", time_info);

        ImGui::NewLine();

        if (!gui_progress.paused())
        {
            if (ImGui::Button("Pause"))
                gui_progress.set_paused(true);

            if (ImGui::IsItemHovered())
            {
                ImGui::BeginTooltip();
                ImGui::Text("Pausing calculation will not save intermediate state!");
                ImGui::Text("You can't resume if you close the program!");
                ImGui::EndTooltip();
            }
        }
        else
        {
            if (ImGui::Button("Resume"))
                gui_progress.set_paused(false);
        }
        ImGui::SameLine();
        ImGui::Text("Also check console for progress..");

        ImGui::End();
    }

    void App::open_dialog()
    {
        busy_ = true;
        if (dialog_ == Dialog::Parameters)
            load_parameters_file();
        else
            load_recording();
        dialog_ = Dialog::None;
        busy_ = false;
        // what the user did to the window meanwhile doesn't count
        ImGui::GetIO().ClearEventsQueue();
        schedule_.input();
    }

    // Start -> Load parameters: the built-in defaults overlaid by a TOML file
    void App::load_parameters_file()
    {
        const auto files = mandeye::fd::OpenFileDialog("Load parameters file", mandeye::fd::Toml_filter, false);
        if (!files.empty() && view_model_.load_parameters(files[0]))
            apply_background();
    }

    // Start -> Load data and process: asks for the recording folder and starts the run
    void App::load_recording()
    {
        const std::string folder = mandeye::fd::SelectFolder("Select recording folder (lidar*.laz + imu*.csv)");
        if (view_model_.start_run(folder))
            run_view_.clear();
    }

    // the view background comes from the loaded settings ([misc] clear_color)
    void App::apply_background()
    {
        const auto &colour = view_model_.preferences().clear_color;
        viewer_.background = Eigen::Vector3f(colour[0], colour[1], colour[2]) * colour[3];
    }

    // the window, with its OpenGL context current; nullptr if there is no OpenGL 3.3
    GLFWwindow *open_window()
    {
        if (!glfwInit())
            return nullptr;
        glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
        glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
        glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
        glfwWindowHint(GLFW_SCALE_TO_MONITOR, GLFW_TRUE); // 800 x 600 of the screen's own pixel size, as its text
        GLFWwindow *window = glfwCreateWindow(800, 600, window_title.c_str(), nullptr, nullptr);
        if (!window)
            return nullptr;
        glfwMakeContextCurrent(window);
        if (!gladLoadGL(glfwGetProcAddress))
            return nullptr;
        glfwSwapInterval(1);
        return window;
    }
}

int run_gui(int, char *argv[])
{
    std::cout << argv[0] << " input_folder parameters(*.toml) output_folder" << std::endl;

    GLFWwindow *window = open_window();
    if (!window)
    {
        const char *reason = nullptr;
        glfwGetError(&reason);
        const std::string message_info = std::string("dMapper's window needs OpenGL 3.3, which this computer doesn't offer") +
                                         (reason ? std::string(" (") + reason + ")" : "") +
                                         ".\nThe command line works without it:\ndMapper <input_folder> <params.toml> <output_folder>";
        std::cerr << message_info << std::endl;
        pfd::message("dMapper", message_info, pfd::choice::ok, pfd::icon::error).result();
        return 1;
    }

    MessageBoxNotifier notifier;
    std::atomic<bool> run_changed{false};
    GuiViewModel view_model(notifier, [&run_changed] {
        run_changed = true;
        glfwPostEmptyEvent(); // wakes the frame loop
    });
    // GUI defaults: default_settings.toml next to the exe, independent of the working directory
    view_model.load_default_parameters(exe_folder() / "default_settings.toml");

    {
        App app(view_model, window, run_changed);
        app.run();
        log_info(view_model.console()) << "window closed after " << app.frames_drawn() << " frames";
    }
    glfwDestroyWindow(window);
    view_model.clear_point_store();
    // Closing the window doesn't wait for a run: its thread may still be working on the view-model, so the program ends
    // here instead of taking the view-model down under it.
    std::exit(0);
}
