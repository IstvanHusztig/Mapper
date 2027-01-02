#include "panels.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <string>

namespace
{
    void divider(const Theme &t)
    {
        ImGui::SameLine(0.0f, px(12.0f));
        const ImVec2 at = ImGui::GetCursorScreenPos();
        ImGui::GetWindowDrawList()->AddLine(ImVec2(at.x, at.y + px(5.0f)), ImVec2(at.x, at.y + ImGui::GetFrameHeight() - px(5.0f)), u32(t.border));
        ImGui::Dummy(ImVec2(1.0f, ImGui::GetFrameHeight()));
        ImGui::SameLine(0.0f, px(12.0f));
    }

    // the menu at the toolbar's right end: the app's settings, Lock Z and the axes (the fixed views are the cube's)
    void main_menu(Camera &camera, ViewOptions &options, const Shortcuts &shortcuts, Request &request)
    {
        if (!ImGui::BeginPopup("menu"))
            return;
        if (ImGui::MenuItem("Settings..."))
            request.app_settings = true;
        ImGui::Separator();
        if (ImGui::MenuItem("Lock Z", shortcut_text(shortcuts.of(Action::LockZ)).c_str(), camera.lock_z(), !camera.orthographic()))
            camera.set_lock_z(!camera.lock_z());
        ImGui::MenuItem("Axes in the map", shortcut_text(shortcuts.of(Action::MapAxes)).c_str(), &options.map_axes);
        ImGui::EndPopup();
    }
}

namespace
{
    // points behind surfaces (10.6m)
    void hiding_controls(ViewOptions &options, const Shortcuts &shortcuts)
    {
        ImGui::Checkbox(("Hide points behind surfaces (" + shortcut_text(shortcuts.of(Action::HideBehind)) + ")").c_str(), &options.hide_behind);
        tooltip("A wall is not looked through: a point is not drawn when nearer points stand all around it, and the trajectory behind\n"
                "a wall is covered. From above or outside, the ceiling and the outer walls then hide what is inside: switch it off there.");
        if (!options.hide_behind)
            return;
        float gap_cm = options.hide_gap_m * 100.0f, margin_cm = options.hide_margin_m * 100.0f;
        ImGui::SetNextItemWidth(px(220.0f));
        if (ImGui::SliderFloat("##hide_gap", &gap_cm, hide_gap_least_m * 100.0f, hide_gap_most_m * 100.0f, "across gaps up to %.0f cm", ImGuiSliderFlags_AlwaysClamp))
            options.hide_gap_m = gap_cm / 100.0f;
        tooltip("The widest empty circle between a wall's points for it to hide what is behind. Larger for a coarse overview;\n"
                "too large, and railings, branches and small openings close too.");
        ImGui::SetNextItemWidth(px(220.0f));
        if (ImGui::SliderFloat("##hide_margin", &margin_cm, hide_margin_least_m * 100.0f, hide_margin_most_m * 100.0f, "what is %.0f cm behind", ImGuiSliderFlags_AlwaysClamp))
            options.hide_margin_m = margin_cm / 100.0f;
        tooltip("Points less than this behind the surface stay, so both layers of a doubled wall are seen while they are closer together.");
        ImGui::Checkbox("Fill surfaces", &options.fill_surfaces);
        tooltip("The empty pixels between a surface's points take the colours of the points around them, so a wall looks closed.\n"
                "The rim of a surface, rails and branches stay points. What is filled is not measured: a hole or a slit narrower than\n"
                "the gap above closes, and so do the two layers of a doubled wall seen along it when they are closer together than that.");
    }

    struct ColourChoice
    {
        const char *name;
        ColourMode mode;
        const char *note = nullptr;
    };
    constexpr ColourChoice colour_choices[] = {{"Height", ColourMode::Height}, {"X", ColourMode::X}, {"Y", ColourMode::Y}, {"Reflectivity, as recorded", ColourMode::Reflectivity}, {"Reflectivity, normalized", ColourMode::NormalizedReflectivity, "Corrected for the angle at which the beam met the surface, or for angle and distance as measured on the recording (setting reflectivity_response). A running recording, or a result saved without it, is shown as recorded"}, {"Recording time", ColourMode::Time}, {"Distance from the sensor", ColourMode::Distance}};

    const char *colour_name(ColourMode mode)
    {
        const auto *const c = std::find_if(std::begin(colour_choices), std::end(colour_choices), [&](const ColourChoice &k) { return k.mode == mode; });
        return c != std::end(colour_choices) ? c->name : "";
    }

    void colour_controls(ViewOptions &options)
    {
        for (const ColourChoice &c : colour_choices)
        {
            if (ImGui::RadioButton(c.name, options.colour_mode == c.mode))
                options.colour_mode = c.mode;
            if (c.note)
                tooltip(c.note);
        }
    }

    void display_controls(ViewOptions &options)
    {
        ImGui::SetNextItemWidth(px(220.0f));
        ImGui::SliderFloat("##size", &options.point_size_px, 1.0f, 10.0f, "point size %.1f px", ImGuiSliderFlags_AlwaysClamp);
        ImGui::SetNextItemWidth(px(220.0f));
        float percent = options.edge_shading * 100.0f;
        if (ImGui::SliderFloat("##edges", &percent, 0.0f, 100.0f, percent < 0.5f ? "edge shading off" : "edge shading %.0f %%", ImGuiSliderFlags_AlwaysClamp))
            options.edge_shading = percent < 0.5f ? 0.0f : percent / 100.0f;
        tooltip("Darkens the cloud where the depth jumps, so walls stand out");
    }

    void cloud_tools(const std::string &merge_blocked, Request &request)
    {
        if (ImGui::MenuItem("Merge cloud...", nullptr, false, merge_blocked.empty()))
            request.merge_dialog = true;
        tooltip(merge_blocked.empty() ? "Two open results into one, by two tie points marked in each" : merge_blocked.c_str());
    }

    // the Point cloud menu (the user, 2026-12-24): what the points are coloured by, how they are drawn, and what is done with
    // them; a click on a group's heading folds it (the user, 2027-01-02)
    void point_cloud_controls(const Look &look, ViewOptions &options, const Shortcuts &shortcuts, const std::string &merge_blocked, Request &request)
    {
        FoldedGroups &folded = options.folded;
        if (group_heading(look.theme, look.fonts, "COLOUR BY", folded.colour_by, colour_name(options.colour_mode)))
            colour_controls(options);
        ImGui::Separator();
        if (group_heading(look.theme, look.fonts, "DISPLAY", folded.display))
            display_controls(options);
        ImGui::Separator();
        if (group_heading(look.theme, look.fonts, "SURFACES", folded.surfaces))
            hiding_controls(options, shortcuts);
        ImGui::Separator();
        if (group_heading(look.theme, look.fonts, "TOOLS", folded.tools))
            cloud_tools(merge_blocked, request);
    }

    void point_cloud_menu(const Look &look, ViewOptions &options, const Shortcuts &shortcuts, const std::string &merge_blocked, Request &request)
    {
        if (!ImGui::BeginPopup("point cloud"))
            return;
        point_cloud_controls(look, options, shortcuts, merge_blocked, request);
        ImGui::EndPopup();
    }
}

namespace
{
    // the Analysis menu's controls, also in the Settings window
    void analysis_controls(const Look &look, AnalysisOptions &analysis, bool running)
    {
        heading(look.theme, look.fonts, "THE NEXT RUN ALSO COMPUTES");
        ImGui::BeginDisabled(running);
        const auto option = [](const char *name, const char *hint, bool &on) {
            ImGui::Checkbox(name, &on);
            tooltip(hint);
        };
        option("Per-term table", "What each term does in every window, saved as window_terms.csv and window_features.csv; a longer run", analysis.window_terms);
        option("Window record", "Each window's result and hand-off, saved in a record_<date-time> folder of the result; a replay can "
                                "start at any window from it (dMapper-cmd --replay-from)", analysis.window_record);
        ImGui::Separator();
        heading(look.theme, look.fonts, "MORE MESSAGES IN THE LOG");
        option("Window verdicts", "A line for each flagged window", analysis.window_verdicts);
        option("Window noise", "Each window's noise model", analysis.window_noise);
        option("Window diagnostics", "What each window did", analysis.window_diagnostics);
        option("Weak-axis check", "What holds a weak window along its weak direction; slow, about 1 s per weak window", analysis.weak_axis_diagnostics);
        option("Iteration convergence", "After how many iterations each window's poses settled", analysis.iteration_convergence);
        option("Stage timing", "How long each step took", analysis.stage_timing);
        ImGui::EndDisabled();
    }

    void analysis_menu(const Look &look, AnalysisOptions &analysis, bool running)
    {
        if (!ImGui::BeginPopup("analysis"))
            return;
        analysis_controls(look, analysis, running);
        ImGui::EndPopup();
    }
}

namespace
{
    // the action whose shortcut is being changed: the next key pressed (with its modifiers) becomes it
    std::optional<Action> capturing;
    std::string capture_note; // what the last change took from another action

    // the key pressed now that a shortcut can take: A-Z, 0-9, F1-F12
    std::string key_pressed()
    {
        for (int k = 0; k < 26; k++)
            if (ImGui::IsKeyPressed(static_cast<ImGuiKey>(ImGuiKey_A + k), false))
                return std::string(1, static_cast<char>('A' + k));
        for (int k = 0; k < 10; k++)
            if (ImGui::IsKeyPressed(static_cast<ImGuiKey>(ImGuiKey_0 + k), false))
                return std::string(1, static_cast<char>('0' + k));
        for (int k = 0; k < 12; k++)
            if (ImGui::IsKeyPressed(static_cast<ImGuiKey>(ImGuiKey_F1 + k), false))
                return "F" + std::to_string(k + 1);
        return {};
    }

    // every shortcut with a button: a click, then the new key; Esc keeps the old one, Backspace leaves it without a key
    // where the window's log goes (the user, 2026-12-17): taken when the field is left or Enter is pressed
    void log_file_control(const Look &look, AppSettings &settings)
    {
        static std::array<char, 1024> text{};
        static bool editing = false;
        if (!editing)
        {
            text.fill('\0');
            settings.log_file.copy(text.data(), std::min(settings.log_file.size(), text.size() - 1));
        }
        const std::string default_file = log_file_path(AppSettings{}).string();
        ImGui::SetNextItemWidth(-1.0f);
        ImGui::InputTextWithHint("##log_file", utf8(default_file).c_str(), text.data(), text.size());
        editing = ImGui::IsItemActive();
        if (ImGui::IsItemDeactivatedAfterEdit())
            settings.log_file = text.data();
        name_tooltip(look.fonts, "Log file",
                "The file where the window writes every message as it happens, so you can read what it did, also after "
                "it closed. The previous session's file is kept beside it, ending in .previous.\n\nLeave it empty to use "
                "the default shown in grey.");
        small_text(look.fonts, look.theme.muted, "Now: " + utf8(log_file_path(settings).string()));
    }

    void shortcut_controls(const Look &look, Shortcuts &shortcuts)
    {
        small_text(look.fonts, look.theme.muted, "Click a shortcut, then press the new key with Ctrl, Shift or Alt as wanted (Esc: keep it, "
                                                 "Backspace: none). The view's fixed directions are on the view cube.");
        if (capturing)
        {
            const ImGuiIO &io = ImGui::GetIO();
            if (ImGui::IsKeyPressed(ImGuiKey_Escape, false))
                capturing = std::nullopt;
            else if (ImGui::IsKeyPressed(ImGuiKey_Backspace, false) || ImGui::IsKeyPressed(ImGuiKey_Delete, false))
            {
                shortcuts.assign(*capturing, Shortcut{});
                capture_note.clear();
                capturing = std::nullopt;
            }
            else if (const std::string key = key_pressed(); !key.empty())
            {
                const Shortcut shortcut{key, io.KeyCtrl, io.KeyShift, io.KeyAlt};
                const std::optional<Action> lost = shortcuts.assign(*capturing, shortcut);
                capture_note = lost ? shortcut_text(shortcut) + " was taken from \"" + action_words(*lost) + "\", which now has none." : std::string();
                capturing = std::nullopt;
            }
        }
        if (ImGui::BeginTable("shortcuts", 2, ImGuiTableFlags_SizingStretchProp))
        {
            for (std::size_t a = 0; a < action_count; a++)
            {
                const Action action = static_cast<Action>(a);
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                ImGui::AlignTextToFramePadding();
                ImGui::TextUnformatted(action_words(action));
                ImGui::TableNextColumn();
                const std::string label = (capturing == action ? std::string("press a key...") : shortcut_text(shortcuts.of(action))) + "##" + action_name(action);
                if (ImGui::Button(label.c_str(), ImVec2(px(130.0f), 0.0f)))
                    capturing = capturing == action ? std::nullopt : std::optional<Action>(action);
            }
            ImGui::EndTable();
        }
        if (!capture_note.empty())
            small_text(look.fonts, look.theme.muted, capture_note);
        if (ImGui::Button("Defaults##shortcuts"))
        {
            shortcuts = Shortcuts{};
            capture_note.clear();
            capturing = std::nullopt;
        }
        tooltip("Every shortcut back to dMapper's own");
    }
}

namespace
{
void result_view_controls(const Look &look, ResultViewOptions &r)
{
    heading(look.theme, look.fonts, "OVERVIEW OF AN OPENED RESULT");
    ImGui::SetNextItemWidth(px(220.0f));
    ImGui::SliderFloat("Finest grid##overview", &r.overview_finest_cm, 2.0f, 20.0f, "%.1f cm", ImGuiSliderFlags_AlwaysClamp);
    name_tooltip(look.fonts, "Finest grid",
            "How much detail is kept of thin things when a result is opened: rails, cables, small objects, edges and corners. "
            "One point is kept in each cube of this size.\n\nSmaller: more detail, but more memory and a slower opening. "
            "Used from the next result you open.");
    ImGui::SetNextItemWidth(px(220.0f));
    ImGui::SliderFloat("Coarsest grid##overview", &r.overview_coarsest_cm, 0.0f, 20.0f, r.overview_coarsest_cm < 0.05f ? "0: full density" : "%.1f cm",
                       ImGuiSliderFlags_AlwaysClamp);
    name_tooltip(look.fonts, "Coarsest grid",
            "How much is kept of large flat surfaces: the middle of walls, floors and ceilings, where few points are enough. "
            "Rough surfaces get a size halfway between the two grids. 0 keeps every point; the same value as the finest grid "
            "gives one even grid everywhere.\n\nThe same setting as \"Flat surfaces\" under Result in the run panel. If the "
            "points would not fit in a quarter of the free memory, both grids are made coarser on their own.");
    heading(look.theme, look.fonts, "MARKED SECTIONS");
    ImGui::Checkbox("Full density for marked sections##marked", &r.marked_full_density);
    name_tooltip(look.fonts, "Full density for marked sections",
            "On: a section you mark for analysis is loaded with every recorded point, not only the thinned overview. Only "
            "the files that cover that section are read.\n\nUsed for the next section you mark.");
    ImGui::SetNextItemWidth(px(220.0f));
    ImGui::SliderFloat("Passes near a spot##marked", &r.spot_near_m, 1.0f, 100.0f, "within %.0f m", ImGuiSliderFlags_AlwaysClamp);
    name_tooltip(look.fonts, "Passes near a spot",
            "When you mark a spot, every time the walk came within this distance of it counts as one pass, and the passes "
            "are listed in the spot's box.\n\nUsed for the next spot you mark.");
    ImGui::SetNextItemWidth(px(220.0f));
    ImGui::SliderFloat("Detail around a spot##marked", &r.spot_detail_m, 0.5f, 20.0f, "within %.1f m", ImGuiSliderFlags_AlwaysClamp);
    name_tooltip(look.fonts, "Detail around a spot",
            "Of each pass, the points within this distance of the spot are loaded with every recorded point, so you can "
            "compare what each pass saw there.\n\nUsed for the next spot you mark.");
    ImGui::ColorEdit3("Places on the map##places", r.place_marker_colour.data(), ImGuiColorEditFlags_NoInputs);
    name_tooltip(look.fonts, "Places on the map", "The colour of the numbered rings that show the places to check in the view.");
    ImGui::ColorEdit3("Sections on the map##sections", r.section_colour.data(), ImGuiColorEditFlags_NoInputs);
    name_tooltip(look.fonts, "Sections on the map", "The colour of the sections you marked: their part of the trajectory, their ring and number.");
}

} // namespace

// the window's own settings that no menu holds: the result view, the log file, the shortcuts (the view and the analysis
// options are in the toolbar's menus; the user, 2026-12-21)
ViewArea settings_window(const Look &look, bool &open, AppSettings &settings)
{
    if (!open)
    {
        capturing = std::nullopt;
        return {};
    }
    ImGui::SetNextWindowSize(ImVec2(px(420.0f), px(520.0f)), ImGuiCond_FirstUseEver);
    const ImGuiViewport *const screen = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(ImVec2(screen->WorkPos.x + screen->WorkSize.x * 0.5f, screen->WorkPos.y + screen->WorkSize.y * 0.5f),
                            ImGuiCond_FirstUseEver, ImVec2(0.5f, 0.5f));
    // its own name: the settings editor's window is "Settings" too (branch review)
    const bool shown = ImGui::Begin("Settings##app", &open, ImGuiWindowFlags_NoCollapse);
    const ViewArea area{ImGui::GetWindowPos().x, ImGui::GetWindowPos().y, ImGui::GetWindowSize().x, ImGui::GetWindowSize().y};
    if (!shown)
    {
        capturing = std::nullopt; // the keys go to the view again (master review of d9b8cb4c)
        ImGui::End();
        return area;
    }
    small_text(look.fonts, look.theme.muted, "The window's own settings, saved as they change. Point at a setting to see what it does.");
    ImGui::Spacing();
    if (ImGui::CollapsingHeader("Result view", ImGuiTreeNodeFlags_DefaultOpen))
        result_view_controls(look, settings.result_view);
    if (ImGui::CollapsingHeader("Log file", ImGuiTreeNodeFlags_DefaultOpen))
        log_file_control(look, settings);
    if (ImGui::CollapsingHeader("Shortcuts", ImGuiTreeNodeFlags_DefaultOpen))
        shortcut_controls(look, settings.shortcuts);
    else
        capturing = std::nullopt;
    ImGui::End();
    return area;
}

bool settings_capturing_key()
{
    return capturing.has_value();
}

ViewArea toolbar(const Look &look, const ViewArea &area, Camera &camera, ViewOptions &options, AnalysisOptions &analysis, const Shortcuts &shortcuts,
                 const ToolbarState &state, Request &request)
{
    const Theme &t = look.theme;
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(px(12.0f), (area.height - ImGui::GetFrameHeight()) * 0.5f));
    begin_panel("Toolbar", area, t.panel);
    ImGui::PopStyleVar();

    if (toggle_button(t, "Panel", state.panel_open))
        request.toggle_run_panel = true;
    tooltip("Show or hide the left panel (the tab's: Processing or Results)");
    ImGui::SameLine();
    if (toggle_button(t, "Log", state.log_open))
        request.toggle_log = true;
    tooltip("Show or hide the run's messages");
    divider(t);

    // the fixed views are the view cube's
    if (ImGui::Button("Reset"))
        camera.look(CameraView::Reset);
    tooltip(("Reset the view (" + shortcut_text(shortcuts.of(Action::ResetView)) + ")").c_str());
    ImGui::SameLine();
    ImGui::NewLine();
    ImGui::SameLine();
    divider(t);

    if (toggle_button(t, "Ortho", camera.orthographic()))
        camera.toggle_orthographic();
    tooltip(("Orthographic projection (" + shortcut_text(shortcuts.of(Action::Orthographic)) + ")").c_str());
    ImGui::SameLine();
    const auto toggle = [&](const char *label, const char *hint, bool &on) {
        if (toggle_button(t, label, on))
            on = !on;
        tooltip(hint);
    };
    toggle("Cloud", "Show the point cloud", options.point_cloud);
    ImGui::SameLine();
    toggle("Trajectory", "Show the trajectory", options.trajectory);
    ImGui::SameLine();
    toggle("Cube", ("Show the view cube and, with Ortho, the scale bar (" + shortcut_text(shortcuts.of(Action::ViewCube)) + ")").c_str(), options.view_cube);
    ImGui::SameLine();
    if (dropdown_button(t, "Point cloud"))
        ImGui::OpenPopup("point cloud");
    const ImVec2 below(ImGui::GetItemRectMin().x, ImGui::GetItemRectMax().y + px(4.0f));
    tooltip("What the points are coloured by, their size and shading, surfaces, and merging two clouds");
    ImGui::SetNextWindowPos(below);
    point_cloud_menu(look, options, shortcuts, state.merge_blocked, request);
    if (state.analysis)
    {
        ImGui::SameLine();
        if (dropdown_button(t, "Analysis"))
            ImGui::OpenPopup("analysis");
        const ImVec2 below_analysis(ImGui::GetItemRectMin().x, ImGui::GetItemRectMax().y + px(4.0f));
        tooltip("What a run also computes to look into it; the map is the same");
        ImGui::SetNextWindowPos(below_analysis);
        analysis_menu(look, analysis, state.running);
    }

    // at the right end, if there is room
    const char *const theme_label = options.dark ? "Light" : "Dark";
    const float right = ImGui::CalcTextSize(theme_label).x + ImGui::GetFrameHeight() + ImGui::GetFontSize() + px(8.0f) +
                        2.0f * ImGui::GetStyle().FramePadding.x + ImGui::GetStyle().ItemSpacing.x;
    ImGui::SameLine();
    const float empty_from = ImGui::GetCursorScreenPos().x;
    const float space = ImGui::GetContentRegionAvail().x - right;
    if (space > 0.0f)
        ImGui::SetCursorPosX(ImGui::GetCursorPosX() + space);
    const float empty_to = ImGui::GetCursorScreenPos().x;
    const float y = ImGui::GetCursorPosY();
    ImGui::SetCursorPosY(y + (ImGui::GetFrameHeight() - px(34.0f)) * 0.5f);
    if (icon_button(t, theme_label, options.dark ? Icon::Sun : Icon::Moon, 0.0f))
        options.dark = !options.dark;
    tooltip("Switch between the dark and the light theme");
    ImGui::SameLine();
    ImGui::SetCursorPosY(y);
    const ImVec2 at = ImGui::GetCursorScreenPos();
    const float side = ImGui::GetFrameHeight();
    if (ImGui::Button("##menu", ImVec2(side, side)))
        ImGui::OpenPopup("menu");
    draw_icon(Icon::Menu, ImVec2(at.x + (side - ImGui::GetFontSize()) * 0.5f, at.y + (side - ImGui::GetFontSize()) * 0.5f), ImGui::GetFontSize(),
              ImGui::GetColorU32(vec4(t.text)));
    tooltip("Menu: settings, Lock Z, the axes in the map");
    main_menu(camera, options, shortcuts, request);

    ImGui::GetWindowDrawList()->AddLine(ImVec2(area.x, area.y + area.height - 1.0f), ImVec2(area.x + area.width, area.y + area.height - 1.0f), u32(t.border));
    ImGui::End();
    return {empty_from, area.y, empty_to - empty_from, area.height};
}

void window_buttons(const Look &look, const ViewArea &area, bool maximized, Request &request)
{
    const Theme &t = look.theme;
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowMinSize, ImVec2(1.0f, 1.0f));
    begin_panel("Window", area, t.panel);
    ImGui::PopStyleVar(2);
    ImDrawList *const d = ImGui::GetWindowDrawList();
    const float width = area.width / 3.0f, r = px(5.0f), thick = std::max(1.0f, px(1.2f));
    const char *const names[3] = {"Minimize", maximized ? "Restore" : "Maximize", "Close"};
    bool *const asked[3] = {&request.minimize, &request.maximize, &request.close};
    for (int k = 0; k < 3; k++)
    {
        const ImVec2 at(area.x + width * static_cast<float>(k), area.y);
        const ImVec2 end(at.x + width, at.y + area.height - 1.0f);
        ImGui::SetCursorScreenPos(at);
        if (ImGui::InvisibleButton(names[k], ImVec2(width, area.height - 1.0f)))
            *asked[k] = true;
        const bool hovered = ImGui::IsItemHovered(), closing = k == 2 && hovered;
        tooltip(names[k]);
        if (hovered)
            d->AddRectFilled(at, end, closing ? IM_COL32(196, 43, 28, 255) : u32(t.border));
        const ImU32 colour = closing ? IM_COL32_WHITE : u32(t.text);
        const ImVec2 c(std::floor((at.x + end.x) * 0.5f), std::floor((at.y + end.y) * 0.5f));
        if (k == 0)
            d->AddLine(ImVec2(c.x - r, c.y), ImVec2(c.x + r, c.y), colour, thick);
        else if (k == 2)
        {
            d->AddLine(ImVec2(c.x - r, c.y - r), ImVec2(c.x + r, c.y + r), colour, thick);
            d->AddLine(ImVec2(c.x - r, c.y + r), ImVec2(c.x + r, c.y - r), colour, thick);
        }
        else if (!maximized)
            d->AddRect(ImVec2(c.x - r, c.y - r), ImVec2(c.x + r, c.y + r), colour, 0.0f, 0, thick);
        else
        {
            // one square in front of another
            const float s = px(2.0f);
            d->AddRect(ImVec2(c.x - r, c.y - r + s), ImVec2(c.x + r - s, c.y + r), colour, 0.0f, 0, thick);
            const ImVec2 behind[] = {ImVec2(c.x - r + s, c.y - r + s), ImVec2(c.x - r + s, c.y - r), ImVec2(c.x + r, c.y - r), ImVec2(c.x + r, c.y + r - s), ImVec2(c.x + r - s, c.y + r - s)};
            d->AddPolyline(behind, 5, colour, 0, thick);
        }
    }
    d->AddLine(ImVec2(area.x, area.y + area.height - 1.0f), ImVec2(area.x + area.width, area.y + area.height - 1.0f), u32(t.border));
    ImGui::End();
}
