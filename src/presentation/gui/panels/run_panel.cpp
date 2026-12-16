#include "panels.h"

#include <place_notes.h>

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

    // what each choice of "What did you see?" means, for someone who doesn't know the terms (the user, 2026-12-16)
    const char *symptom_explanation(const std::string &symptom)
    {
        if (symptom == "pose error")
            return "The path is in the wrong place or turned here: it jumps or steps sideways, or the cloud around it sits offset from the rest of the map";
        if (symptom == "doubled wall")
            return "One wall shows twice, side by side or crossing at a small angle: two passes over the same place were put slightly apart";
        if (symptom == "bent passage")
            return "A straight passage or wall comes out curved or kinked in the map";
        if (symptom == "blurred or missing surface")
            return "A surface is thick and fuzzy instead of a thin sheet, or a part you walked past is missing or full of holes";
        if (symptom == "other")
            return "Anything else: say what in your note";
        return "";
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

void run_panel(const Look &look, const ViewArea &area, GuiViewModel &view_model, const Shortcuts &shortcuts, Session &shown, const PlacesView &places,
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

    // the places to check of the result shown (per-term-probes 10.3), as the user's notes (10.3b, the user 2026-12-16):
    // each in a box with its number (a click moves the view there) and a delete button, its text wrapped and editable;
    // a place added at the picked node; the list saved with the result after every change (app.cpp)
    if (places.result_shown && !running)
    {
        separator();
        ImGui::TextUnformatted(("Places to check (" + std::to_string(shown.places.size()) + ")").c_str());
        if (shown.places.empty() && !shown.places_note.empty())
            small_text(look.fonts, t.muted, shown.places_note);
        // the boxes in the panel itself, which scrolls (the user, 2026-12-16: a list of its own scrolled even for one box)
        if (!shown.places.empty())
        {
            const ImGuiStyle &style = ImGui::GetStyle();
            for (std::size_t k = 0; k < shown.places.size(); k++)
            {
                ScenePlace &p = shown.places[k];
                ImGui::PushID(p.id.c_str());
                ImGui::PushStyleColor(ImGuiCol_Border, vec4(selected_place == k ? t.accent : t.muted));
                if (ImGui::BeginChild("##box", ImVec2(-1.0f, 0.0f), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY))
                {
                    // the header (the user's look, 2026-12-16): the arrow opens and closes the box (closed at first), the
                    // target button and the number go to the place, the bin deletes it
                    bool &open = *ImGui::GetStateStorage()->GetBoolRef(ImGui::GetID("##open"), false);
                    if (ImGui::ArrowButton("##open", open ? ImGuiDir_Down : ImGuiDir_Right))
                        open = !open;
                    tooltip(open ? "Close the box" : "Open the box: the title, what you saw and your note");
                    ImGui::SameLine();
                    ImGui::BeginDisabled(!p.located);
                    if (icon_only_button(t, "##go", Icon::Target))
                        request.go_to_place = k;
                    ImGui::EndDisabled();
                    tooltip(p.located ? "Show it in the view" : "Its windows have no node in the trajectory: it can't be shown");
                    ImGui::SameLine();
                    ImGui::AlignTextToFramePadding();
                    const std::string number = std::to_string(k + 1) + (p.end_time_s ? "   section, marked by you" : p.added ? "   added by you" : "   found by the run");
                    ImGui::PushStyleColor(ImGuiCol_Text, vec4(selected_place == k ? t.accent : t.muted));
                    if (ImGui::Selectable(number.c_str(), false, ImGuiSelectableFlags_None,
                                          ImVec2(ImGui::GetContentRegionAvail().x - ImGui::GetFrameHeight() - style.ItemSpacing.x, 0.0f)) &&
                        p.located)
                        request.go_to_place = k;
                    ImGui::PopStyleColor();
                    ImGui::SameLine();
                    if (icon_only_button(t, "##delete", Icon::Trash, true))
                        request.delete_place = k;
                    tooltip("Delete this place (saved with the result)");
                    const float width = ImGui::GetContentRegionAvail().x;
                    if (!open)
                    {
                        // closed: the title alone, wrapped; a click on it opens the box
                        ImGui::PushFont(look.fonts.strong, text_size);
                        ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + width);
                        ImGui::TextUnformatted(p.title.empty() ? "(no title)" : p.title.c_str());
                        ImGui::PopTextWrapPos();
                        ImGui::PopFont();
                        if (ImGui::IsItemClicked())
                            open = true;
                        tooltip("Click to open the box");
                    }
                    else
                    {
                    // the title and the note, each wrapped in the box and editable
                    const auto height_of = [&](const std::string &text, float extra_lines) {
                        const float wrap = std::max(width - 2.0f * style.FramePadding.x - style.ScrollbarSize, 1.0f);
                        return ImGui::CalcTextSize(text.empty() ? " " : text.c_str(), nullptr, false, wrap).y + 2.0f * style.FramePadding.y +
                               extra_lines * ImGui::GetTextLineHeight();
                    };
                    ImGui::PushFont(look.fonts.strong, text_size);
                    text_field_multiline("##title", p.title, ImVec2(width, height_of(p.title, 0.0f)));
                    ImGui::PopFont();
                    if (ImGui::IsItemDeactivatedAfterEdit())
                        request.places_changed = true;
                    tooltip("The place's title: type to change it; it is saved when you leave the field");
                    // what the user saw there (10.4)
                    ImGui::SetNextItemWidth(width);
                    if (ImGui::BeginCombo("##symptom", p.symptom.empty() ? "What did you see?  -" : p.symptom.c_str()))
                    {
                        if (ImGui::Selectable("-", p.symptom.empty()) && !p.symptom.empty())
                        {
                            p.symptom.clear();
                            request.places_changed = true;
                        }
                        tooltip("Nothing chosen yet");
                        for (const std::string &symptom : place_symptoms())
                        {
                            if (ImGui::Selectable(symptom.c_str(), p.symptom == symptom) && p.symptom != symptom)
                            {
                                p.symptom = symptom;
                                request.places_changed = true;
                            }
                            tooltip(symptom_explanation(symptom));
                        }
                        ImGui::EndCombo();
                    }
                    tooltip(p.symptom.empty() ? "What you saw at this place" : symptom_explanation(p.symptom));
                    text_field_multiline("##words", p.words, ImVec2(width, height_of(p.words, 1.0f)));
                    if (p.words.empty() && !ImGui::IsItemActive())
                        ImGui::GetWindowDrawList()->AddText(ImVec2(ImGui::GetItemRectMin().x + style.FramePadding.x, ImGui::GetItemRectMin().y + style.FramePadding.y),
                                                            u32(t.muted), "Your note...");
                    if (ImGui::IsItemDeactivatedAfterEdit())
                        request.places_changed = true;
                    tooltip("Your note: type to change it; it is saved when you leave the field");
                    }
                }
                ImGui::EndChild();
                ImGui::PopStyleColor();
                ImGui::PopID();
            }
        }
        // a place at the picked node; the found places brought back
        if (icon_button(t, "Add place", Icon::None, ImGui::GetContentRegionAvail().x, false, places.node_picked))
            request.add_place = true;
        tooltip(places.node_picked ? "A place at the picked node of the trajectory, at the end of the list" : "Click a node of the trajectory first");
        // a section of the trajectory, from one picked node to another (10.4)
        if (!places.section_from_s)
        {
            if (icon_button(t, "Start a section here", Icon::None, ImGui::GetContentRegionAvail().x, false, places.node_picked))
                request.start_section = true;
            tooltip(places.node_picked ? "The picked node is the section's first; then click its last node" : "Click a node of the trajectory first");
        }
        else
        {
            small_text(look.fonts, t.accent, "Section from " + clock_text(*places.section_from_s) + ": click its last node on the trajectory");
            const float half = (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x) * 0.5f;
            if (icon_button(t, "End the section here", Icon::None, half, true, places.section_end_ok))
                request.end_section = true;
            tooltip(places.section_end_ok ? "The section from its first node to the picked one, at the end of the list" : "Click another node of the trajectory");
            ImGui::SameLine();
            if (icon_button(t, "Cancel", Icon::None, half))
                request.cancel_section = true;
        }
        if (places.found_missing > 0)
        {
            ImGui::PushFont(look.fonts.text, small_text_size);
            if (ImGui::SmallButton(("Add the found places again (" + std::to_string(places.found_missing) + ")").c_str()))
                request.restore_found_places = true;
            ImGui::PopFont();
            tooltip("The places the run's readings gave that are no longer in the list, at its end");
        }
        if (!places.save_error.empty())
            small_text(look.fonts, t.error, "Not saved: " + utf8(places.save_error));
        small_text(look.fonts, t.muted, "Places to check are investigation triggers from the run's own readings, not a verdict on the map; the list and your notes are saved in the result folder.");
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
