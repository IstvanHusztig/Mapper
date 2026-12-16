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
        on_off("Consistency", config.use_consistency);
        if (!view_model.parameters_warning().empty())
            small_text(look.fonts, look.theme.warning, utf8(view_model.parameters_warning()));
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

void run_panel(const Look &look, const ViewArea &area, GuiViewModel &view_model, const Shortcuts &shortcuts, const Session &shown,
               std::optional<std::size_t> selected_place, Request &request)
{
    const Theme &t = look.theme;
    const bool running = view_model.running();
    const RunStatus status = view_model.status();

    begin_panel("Run", area, t.panel);
    // the text runs out of the panel in a very low window: it scrolls
    ImGui::BeginChild("content", ImVec2(0.0f, 0.0f), ImGuiChildFlags_None, ImGuiWindowFlags_NoBackground);

    heading(t, look.fonts, "RUN");
    ImGui::BeginDisabled(running);
    small_text(look.fonts, t.muted, "Parameters");
    // during a run the file it started with, which can't change meanwhile
    if (path_field(t, look.fonts, "parameters", Icon::File, running ? view_model.run_parameters() : view_model.active_parameters(), "",
                   "Load processing settings from a TOML file", &request.edit_settings))
        request.load_parameters = true;
    small_text(look.fonts, t.muted, "Recording");
    if (path_field(t, look.fonts, "recording", Icon::Folder, view_model.recording(), "none picked",
                   ("Pick a folder with lidar*.laz and imu*.csv files (" + shortcut_text(shortcuts.of(Action::LoadRecording)) + ")").c_str()))
        request.load_recording = true;
    if (!view_model.recording_problem().empty())
        small_text(look.fonts, t.error, utf8(view_model.recording_problem()));
    ImGui::EndDisabled();

    ImGui::Dummy(ImVec2(0.0f, px(2.0f)));
    ImGui::PushFont(look.fonts.strong, text_size);
    if (icon_button(t, "Start processing", Icon::Play, ImGui::GetContentRegionAvail().x, true, view_model.can_start()))
        request.start = true;
    ImGui::PopFont();
    tooltip(running ? "A run is going" : view_model.can_start() ? "Load the recording, process it and save the result (lio_result_<n>) in its folder" : "Pick a recording first");

    // a saved result into the view, from its folder alone (per-term-probes 10.2)
    if (icon_button(t, "Open result", Icon::Folder, ImGui::GetContentRegionAvail().x, false, !running))
        request.open_saved_result = true;
    tooltip(running ? "A run is going" : "Show a saved result (a lio_result_<n> or the CLI's output folder) without processing; the recording is not needed");
    if (const GuiViewModel::LoadingProgress loading = view_model.loading_progress(); !loading.step.empty())
    {
        ImGui::TextUnformatted(("Opening " + utf8(std::filesystem::path(loading.folder).filename().string())).c_str());
        const float share = loading.counting_chunks && loading.chunks ? static_cast<float>(loading.chunks_done) / static_cast<float>(loading.chunks) : -1.0f;
        char line[160];
        if (loading.counting_chunks)
            std::snprintf(line, sizeof(line), "%s: %zu of %zu", loading.step.c_str(), loading.chunks_done, loading.chunks);
        else
            std::snprintf(line, sizeof(line), "%s", loading.step.c_str());
        // a blinking bar when the step has no count (progress_bar)
        progress_bar(share, line);
        small_text(look.fonts, t.muted, std::to_string(static_cast<int>(loading.elapsed_s)) + " s. A large result takes minutes the first time; its overview is saved for the next opening.");
    }
    else if (const std::string error = view_model.result_error(); !error.empty())
        small_text(look.fonts, t.error, "Not shown: " + error);

    // the places to check of the result shown (per-term-probes 10.3): a click moves the view there
    if (!shown.places.empty() || !shown.places_note.empty())
    {
        separator();
        ImGui::TextUnformatted(("Places to check (" + std::to_string(shown.places.size()) + ")").c_str());
        if (shown.places.empty())
            small_text(look.fonts, t.muted, shown.places_note);
        else if (ImGui::BeginChild("##places", ImVec2(-1.0f, std::min(px(260.0f), px(46.0f) * static_cast<float>(shown.places.size()) + px(8.0f))),
                                   ImGuiChildFlags_None))
        {
            for (std::size_t k = 0; k < shown.places.size(); k++)
            {
                const ScenePlace &p = shown.places[k];
                ImGui::PushID(static_cast<int>(k));
                const std::string label = std::to_string(k + 1) + ". " + p.words;
                ImGui::PushTextWrapPos(ImGui::GetContentRegionAvail().x);
                if (ImGui::Selectable("##place", selected_place == k, ImGuiSelectableFlags_None,
                                      ImVec2(0.0f, ImGui::CalcTextSize(label.c_str(), nullptr, false, ImGui::GetContentRegionAvail().x).y)) &&
                    p.located)
                    request.go_to_place = k;
                ImGui::SameLine(0.0f, 0.0f);
                ImGui::SetCursorPosX(ImGui::GetCursorPosX() - ImGui::GetItemRectSize().x);
                ImGui::TextWrapped("%s", label.c_str());
                ImGui::PopTextWrapPos();
                if (!p.located && ImGui::IsItemHovered())
                    ImGui::SetTooltip("Its windows have no node in the trajectory: it can't be shown");
                ImGui::PopID();
            }
        }
        if (!shown.places.empty())
            ImGui::EndChild();
        small_text(look.fonts, t.muted, "Places to check are investigation triggers from the run's own readings, not a verdict on the map.");
    }

    separator();
    heading(t, look.fonts, "SETTINGS");
    settings_summary(look, view_model);
    separator();

    switch (status.state)
    {
    case RunState::NothingLoaded:
        small_text(look.fonts, t.muted, "Load a parameter file if you want other settings, pick a recording folder, then start processing.");
        break;
    case RunState::Ready:
        small_text(look.fonts, t.muted, "Ready to process.");
        break;
    case RunState::Running:
        stage_list(look, view_model);
        break;
    case RunState::Finished:
        if (status.summary)
            result_card(look, *status.summary, request);
        separator();
        stage_list(look, view_model);
        break;
    case RunState::Failed:
        problem(look, "The run failed; nothing was saved", status.reason);
        separator();
        stage_list(look, view_model);
        break;
    case RunState::Refused:
        problem(look, "The settings refuse this run", status.reason);
        break;
    }
    ImGui::EndChild();
    ImGui::End();
}
