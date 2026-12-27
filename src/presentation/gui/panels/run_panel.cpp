#include "panels.h"

#include <cstdio>
#include <filesystem>

namespace
{
    // a name on the left, a value on the right
    void row(const Look &look, const char *name, const std::string &value, const Colour &colour)
    {
        ImGui::PushFont(look.fonts.text, small_text_size);
        ImGui::TextColored(vec4(look.theme.muted), "%s", name);
        ImGui::SameLine();
        const float space = ImGui::GetContentRegionAvail().x - ImGui::CalcTextSize(value.c_str()).x;
        if (space > 0.0f)
            ImGui::SetCursorPosX(ImGui::GetCursorPosX() + space);
        ImGui::TextColored(vec4(colour), "%s", value.c_str());
        ImGui::PopFont();
    }

    void separator()
    {
        ImGui::Dummy(ImVec2(0.0f, px(2.0f)));
        ImGui::Separator();
        ImGui::Dummy(ImVec2(0.0f, px(2.0f)));
    }

    void settings_summary(const Look &look, const GuiViewModel &view_model)
    {
        const OdometryConfig &config = view_model.config();
        const auto on_off = [&](const char *name, bool on) { row(look, name, on ? "on" : "off", on ? look.theme.text : look.theme.muted); };
        on_off("Loop closure", config.use_loop_closure);
        on_off("Passage fit", config.use_passage_fit);
        on_off("Pattern matching", config.use_surface_pattern);
        on_off("Consistency", config.use_consistency);
        if (!view_model.parameters_warning().empty())
            note(look.theme, look.fonts, Note::Warning, utf8(view_model.parameters_warning()));
    }

    void result_card(const Look &look, const RunSummary &s, Request &request)
    {
        ImGui::PushFont(look.fonts.strong, text_size);
        ImGui::TextColored(vec4(look.theme.ok), "Saved");
        ImGui::PopFont();
        ImGui::SameLine();
        ImGui::TextUnformatted(utf8(short_name(s.folder)).c_str());
        tooltip(utf8(s.folder).c_str());

        char text[64];
        snprintf(text, sizeof(text), "%.1f m", s.trajectory_length_m);
        row(look, "Path length", text, look.theme.text);
        row(look, "Duration", clock_text(s.elapsed_seconds), look.theme.text);
        tooltip("Processing without loading and saving, as in the results file");
        if (s.loops_closed)
            row(look, "Loops closed", std::to_string(*s.loops_closed), look.theme.text);
        if (s.passage_fit.ran)
        {
            row(look, "Passage fit", s.passage_fit.status, s.passage_fit.status == "failed" ? look.theme.error : look.theme.text);
            for (const PassagePortionOutcome &p : s.passage_fit.portions)
            {
                snprintf(text, sizeof(text), "   Portion %d", p.portion);
                row(look, text, p.status, look.theme.text);
                if (!p.reason.empty())
                    tooltip(utf8(p.reason).c_str());
            }
        }
        if (s.windows_flagged)
        {
            snprintf(text, sizeof(text), "%d of %d", *s.windows_flagged, s.windows_judged);
            row(look, "Windows flagged", text, *s.windows_flagged > 0 ? look.theme.warning : look.theme.text);
            tooltip("Windows worth a look; not a statement about the map's accuracy");
        }
        for (const std::string &warning : s.warnings)
            note(look.theme, look.fonts, Note::Warning, utf8(warning));
        if (icon_button(look.theme, "Open folder", Icon::Folder, ImGui::GetContentRegionAvail().x))
            request.open_result = true;
    }

    void problem(const Look &look, const char *title, const std::string &reason)
    {
        ImGui::PushFont(look.fonts.strong, text_size);
        ImGui::TextColored(vec4(look.theme.error), "%s", title);
        ImGui::PopFont();
        small_text(look.fonts, look.theme.text, utf8(reason));
    }
}

void begin_panel(const char *name, const ViewArea &area, const Colour &background)
{
    ImGui::SetNextWindowPos(ImVec2(area.x, area.y));
    ImGui::SetNextWindowSize(ImVec2(area.width, area.height));
    ImGui::PushStyleColor(ImGuiCol_WindowBg, vec4(background));
    ImGui::Begin(name, nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoBringToFrontOnFocus);
    ImGui::PopStyleColor();
}

namespace
{
    // the parameter file with what it switches on, the recording, Start processing
    void run_inputs(const Look &look, GuiViewModel &view_model, const Shortcuts &shortcuts, Request &request)
    {
        const Theme &t = look.theme;
        const bool busy = view_model.busy(); // its run goes or waits: what it was started with stays
        ImGui::BeginDisabled(busy);
        small_text(look.fonts, t.muted, "Parameters");
        if (path_field(t, look.fonts, "parameters", Icon::File, view_model.active_parameters(), "",
                       "Load processing settings from a TOML file", &request.edit_settings))
            request.load_parameters = true;
        ImGui::EndDisabled();
        settings_summary(look, view_model);
        ImGui::BeginDisabled(busy);
        small_text(look.fonts, t.muted, "Recording");
        if (path_field(t, look.fonts, "recording", Icon::Folder, view_model.recording(), "none picked",
                       ("Pick a folder with lidar*.laz and imu*.csv files (" + shortcut_text(shortcuts.of(Action::LoadRecording)) + ")").c_str()))
            request.load_recording = true;
        if (!view_model.recording_problem().empty())
            note(t, look.fonts, Note::Error, utf8(view_model.recording_problem()));
        ImGui::EndDisabled();

        ImGui::Dummy(ImVec2(0.0f, px(2.0f)));
        ImGui::PushFont(look.fonts.strong, text_size);
        const bool others = view_model.running() || view_model.runs_waiting() > 0;
        if (icon_button(t, others && !busy ? "Add to the queue" : "Start processing", Icon::Play, ImGui::GetContentRegionAvail().x, true, view_model.can_start()))
            request.start = true;
        ImGui::PopFont();
        tooltip(busy                       ? "This tab's run goes, or waits for its turn"
                : !view_model.can_start() ? "Pick a recording first"
                : others                  ? "Runs go one after the other: this one starts when those before it have ended"
                                          : "Load the recording, process it and save the result (lio_result_<n>) in its folder");
    }

    // a saved result into the view, from its folder alone (per-term-probes 10.2), like the recording (the user, 2026-12-17)
    void result_input(const Look &look, const GuiViewModel &view_model, Request &request)
    {
        const Theme &t = look.theme;
        small_text(look.fonts, t.muted, "Result");
        if (path_field(t, look.fonts, "result", Icon::Folder, view_model.results().folder(view_model.results().selected()), "none opened",
                       "Show a saved result (a lio_result_<n> or the CLI's output folder) without processing; the recording is not needed"))
            request.open_saved_result = true;
        if (view_model.results().waiting(view_model.results().selected()).empty())
            return;
        note(t, look.fonts, Note::Info, view_model.results_held()
                                            ? "Waiting for scan processing."
                                            : "Waiting: another result is being read.");
    }

    // a result being opened: its step and progress; else why the last one was not shown
    void opening_result(const Look &look, const GuiViewModel &view_model)
    {
        const OpenResult::LoadingProgress loading = view_model.result().loading_progress();
        if (loading.step.empty())
        {
            if (const std::string error = view_model.result().result_error(); !error.empty())
                note(look.theme, look.fonts, Note::Error, "Not shown: " + error);
            return;
        }
        ImGui::TextUnformatted(("Opening " + utf8(std::filesystem::path(loading.folder).filename().string())).c_str());
        const float share = loading.counting_chunks && loading.chunks ? static_cast<float>(loading.chunks_done) / static_cast<float>(loading.chunks) : -1.0f;
        char line[160];
        if (loading.counting_chunks)
            std::snprintf(line, sizeof(line), "%s: %zu of %zu", loading.step.c_str(), loading.chunks_done, loading.chunks);
        else
            std::snprintf(line, sizeof(line), "%s", loading.step.c_str());
        // a blinking bar when the step has no count (progress_bar)
        progress_bar(share, line);
        small_text(look.fonts, look.theme.muted, std::to_string(static_cast<int>(loading.elapsed_s)) + " s. A large result takes minutes the first time; its overview is saved for the next opening.");
    }

    // the overview's density under the shown result (per-term-probes 10.6e, the user 2026-12-17: flat surfaces thinned
    // too much): the Settings window's coarsest grid, applied by opening the result again
    void overview_density(const Look &look, const GuiViewModel &view_model, ResultViewOptions &result_view, Request &request)
    {
        if (!ImGui::TreeNode("Overview density"))
            return;
        ImGui::SetNextItemWidth(px(170.0f));
        ImGui::SliderFloat("Flat surfaces##density", &result_view.overview_coarsest_cm, 0.0f, 20.0f, result_view.overview_coarsest_cm < 0.05f ? "0: full density" : "%.1f cm", ImGuiSliderFlags_AlwaysClamp);
        tooltip("One point kept per cube of this size on the inside of large flat walls, floors and ceilings (the Settings "
                "window's coarsest grid; default 2 cm). Smaller shows them denser and adds points. 0: full density, every "
                "point the recording has (one per millimetre), as far as the free memory holds them; the first building takes longer and the saved overview is large");
        const bool idle = view_model.may_read() && view_model.result().loading_progress().step.empty();
        ImGui::BeginDisabled(!idle);
        if (ImGui::SmallButton("Rebuild overview"))
            request.rebuild_overview = true;
        ImGui::EndDisabled();
        tooltip("Opens the result again with these values: every chunk file is read again (about 40 s for a large result); "
                "the new overview is saved for the next opening. Your marks stay. How many points the view draws is measured on "
                "this computer");
        ImGui::TreePop();
    }

    // the stages with their times, until another tab's run takes their place
    void stages_of_last_run(const Look &look, GuiViewModel &view_model)
    {
        if (!view_model.run_here())
            return;
        separator();
        stage_list(look, view_model);
    }

    // how the run stands: what to do next, its stages, its result or why it failed
    void run_state(const Look &look, GuiViewModel &view_model, Request &request)
    {
        const RunStatus status = view_model.status();
        switch (status.state)
        {
        case RunState::NothingLoaded:
            break;
        case RunState::Ready:
            small_text(look.fonts, look.theme.muted, "Ready to process.");
            break;
        case RunState::Queued:
            note(look.theme, look.fonts, Note::Info, view_model.queue_place() == 1 ? "Queued: the next to run." : "Queued: number " + std::to_string(view_model.queue_place()) + " in the queue.");
            if (icon_button(look.theme, "Take out of the queue", Icon::None, ImGui::GetContentRegionAvail().x))
                request.leave_queue = true;
            break;
        case RunState::Running:
            stage_list(look, view_model);
            break;
        case RunState::Finished:
            if (status.summary)
                result_card(look, *status.summary, request);
            stages_of_last_run(look, view_model);
            break;
        case RunState::Failed:
            problem(look, "The run failed; nothing was saved", status.reason);
            stages_of_last_run(look, view_model);
            break;
        case RunState::Cancelled:
            small_text(look.fonts, look.theme.muted, "Stopped; nothing was saved.");
            break;
        case RunState::Refused:
            problem(look, "The settings refuse this run", status.reason);
            break;
        }
    }
}

void run_panel(const Look &look, const ViewArea &area, GuiViewModel &view_model, const Shortcuts &shortcuts, Request &request)
{
    begin_panel("Run", area, look.theme.panel);
    // the text runs out of the panel in a very low window: it scrolls
    ImGui::BeginChild("content", ImVec2(0.0f, 0.0f), ImGuiChildFlags_None, ImGuiWindowFlags_NoBackground);
    heading(look.theme, look.fonts, "PROCESSING");
    run_inputs(look, view_model, shortcuts, request);
    separator();
    run_state(look, view_model, request);
    ImGui::EndChild();
    ImGui::End();
}

void result_panel(const Look &look, const ViewArea &area, const GuiViewModel &view_model, Session &shown, const PlacesView &places,
                  ResultViewOptions &result_view, Request &request)
{
    begin_panel("Result", area, look.theme.panel);
    ImGui::BeginChild("content", ImVec2(0.0f, 0.0f), ImGuiChildFlags_None, ImGuiWindowFlags_NoBackground);
    heading(look.theme, look.fonts, "RESULT");
    result_input(look, view_model, request);
    opening_result(look, view_model);
    if (places.result_shown && view_model.may_read())
        overview_density(look, view_model, result_view, request);
    // the places to check of the result shown (per-term-probes 10.3, 10.3b, 10.4)
    if (places.result_shown)
    {
        separator();
        places_list(look, shown, places, request.places);
    }
    ImGui::EndChild();
    ImGui::End();
}
