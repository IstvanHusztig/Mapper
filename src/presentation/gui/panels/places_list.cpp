// The places to check of the shown result as the user's notes (per-term-probes 10.3, 10.3b, the user 2026-12-16): each in
// a box that opens and closes, with its number (a click moves the view there), a delete button, its title, what was seen
// and a note, wrapped and editable; and the map's menu of marks (10.4). What the user asks goes back as a PlaceRequest,
// applied by PlaceMarks.
#include "panels.h"

#include <cstdio>

#include <place_notes.h>

#include "run_view.h"

#include <algorithm>

namespace
{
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

    const char *kind_of(const ScenePlace &p)
    {
        return p.merging() ? "   tie point" : p.spot ? "   spot, marked by you" : p.end_time_s ? "   section, marked by you" : p.added ? "   added by you" : "   found by the run";
    }

    std::string point_count_text(std::size_t points); // below

    // a spot's or a section's full density in a menu (10.4d): show or hide, unload or load again
    void density_items(bool hidden, bool unloaded, std::size_t k, PlaceRequest &request)
    {
        if (!unloaded && ImGui::MenuItem(hidden ? "Show the points" : "Hide the points"))
            (hidden ? request.show_place : request.hide_place) = k;
        if (ImGui::MenuItem(unloaded ? "Load the points" : "Unload the points"))
            (unloaded ? request.reload_place : request.unload_place) = k;
        if (ImGui::MenuItem("Export the points..."))
            request.export_place = k;
    }


    // the eye of a spot's or a section's full density (10.4d): hide it (not drawn, not counted in the frame), show it,
    // or load it again after it was unloaded
    void density_eye(const Look &look, const ScenePlace &p, std::size_t k, PlaceRequest &request)
    {
        const bool shown = !p.hidden && !p.unloaded;
        if (icon_only_button(look.theme, "##eye", shown ? Icon::Eye : Icon::EyeShut))
        {
            if (p.unloaded)
                request.reload_place = k;
            else if (p.hidden)
                request.show_place = k;
            else
                request.hide_place = k;
        }
        tooltip(p.unloaded ? "Its points are unloaded: load them again at full density"
                : p.hidden ? "Hidden: its points stay in memory and are not drawn. Show them again"
                           : "Hide its points: they stay in memory, are not drawn and make the view no slower; the rest of "
                             "the cloud comes back where they lie. Right-click the box to unload them");
        ImGui::SameLine();
    }

    // the header: the arrow opens and closes the box (closed at first), the target button and the number go to the
    // place, the eye shows or hides its full density, the bin deletes it
    void box_header(const Look &look, const ScenePlace &p, std::size_t k, bool selected, bool &open, PlaceRequest &request)
    {
        const Theme &t = look.theme;
        if (ImGui::ArrowButton("##open", open ? ImGuiDir_Down : ImGuiDir_Right))
            open = !open;
        tooltip(open ? "Close the box" : p.merging() ? "Open the box: its name" : "Open the box: the title, what you saw and your note");
        ImGui::SameLine();
        ImGui::BeginDisabled(!p.located);
        if (icon_only_button(t, "##go", Icon::Target))
            request.go_to_place = k;
        ImGui::EndDisabled();
        tooltip(p.located ? "Show it in the view" : "Its windows have no node in the trajectory: it can't be shown");
        ImGui::SameLine();
        ImGui::AlignTextToFramePadding();
        ImGui::PushStyleColor(ImGuiCol_Text, vec4(selected ? t.accent : t.muted));
        const bool dense = p.analysis || p.end_time_s;
        const float icons = dense ? 3.0f : 1.0f;
        const float width = ImGui::GetContentRegionAvail().x - icons * (ImGui::GetFrameHeight() + ImGui::GetStyle().ItemSpacing.x);
        if (ImGui::Selectable((std::to_string(k + 1) + kind_of(p)).c_str(), false, ImGuiSelectableFlags_None, ImVec2(width, 0.0f)) && p.located)
            request.go_to_place = k;
        ImGui::PopStyleColor();
        ImGui::SameLine();
        if (dense)
        {
            density_eye(look, p, k, request);
            if (icon_only_button(t, "##export", Icon::Export))
                request.export_place = k;
            tooltip("Export all its recorded points into a LAZ file, for CloudCompare for example");
            ImGui::SameLine();
        }
        if (icon_only_button(t, "##delete", Icon::Trash, true))
            request.delete_place = k;
        tooltip("Delete this place (saved with the result)");
    }

    // closed: the title alone, wrapped; a click on it opens the box
    void closed_title(const Look &look, const ScenePlace &p, bool &open)
    {
        ImGui::PushFont(look.fonts.strong, text_size);
        ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + ImGui::GetContentRegionAvail().x);
        ImGui::TextUnformatted(p.title.empty() ? "(no title)" : p.title.c_str());
        ImGui::PopTextWrapPos();
        ImGui::PopFont();
        if (ImGui::IsItemClicked())
            open = true;
        tooltip("Click to open the box");
    }

    // the height of a wrapped text field of this width, with room for extra lines
    float field_height(const std::string &text, float width, float extra_lines)
    {
        const ImGuiStyle &style = ImGui::GetStyle();
        const float wrap = std::max(width - 2.0f * style.FramePadding.x - style.ScrollbarSize, 1.0f);
        return ImGui::CalcTextSize(text.empty() ? " " : text.c_str(), nullptr, false, wrap).y + 2.0f * style.FramePadding.y +
               extra_lines * ImGui::GetTextLineHeight();
    }

    // what the user saw there (10.4); true when it changed
    bool symptom_choice(ScenePlace &p, float width)
    {
        bool changed = false;
        ImGui::SetNextItemWidth(width);
        if (ImGui::BeginCombo("##symptom", p.symptom.empty() ? "What did you see?" : p.symptom.c_str()))
        {
            for (const std::string &symptom : place_symptoms())
            {
                if (ImGui::Selectable(symptom.c_str(), p.symptom == symptom))
                {
                    p.symptom = p.symptom == symptom ? std::string() : symptom; // the chosen one again takes it back
                    changed = true;
                }
                tooltip(symptom_explanation(symptom));
            }
            ImGui::EndCombo();
        }
        tooltip(p.symptom.empty() ? "What you saw at this place" : symptom_explanation(p.symptom));
        return changed;
    }

    // open: the title, what was seen and the note, each wrapped in the box and editable; true when one changed, with the
    // field typed in (an undo step per field, D35) in field
    bool open_fields(const Look &look, ScenePlace &p, std::string &field)
    {
        const float width = ImGui::GetContentRegionAvail().x;
        ImGui::PushFont(look.fonts.strong, text_size);
        text_field_multiline("##title", p.title, ImVec2(width, field_height(p.title, width, 0.0f)));
        ImGui::PopFont();
        // saved as it is typed (master review of 606386d4: a field that disappears while active is never left)
        bool changed = ImGui::IsItemEdited();
        if (changed)
            field = p.id + ":title";
        tooltip(p.merging() ? "The tie point's name: give the same thing the same name in the other cloud, and Merge cloud... pairs the two"
                          : "The place's title: type to change it; it is saved as you type");
        if (p.merging()) // it marks a thing to be found again, nothing wrong: only its name is used
            return changed;
        changed |= symptom_choice(p, width);
        text_field_multiline("##words", p.words, ImVec2(width, field_height(p.words, width, 1.0f)));
        if (p.words.empty() && !ImGui::IsItemActive())
        {
            const ImVec2 padding = ImGui::GetStyle().FramePadding;
            ImGui::GetWindowDrawList()->AddText(ImVec2(ImGui::GetItemRectMin().x + padding.x, ImGui::GetItemRectMin().y + padding.y), u32(look.theme.muted),
                                                "Your note...");
        }
        if (ImGui::IsItemEdited())
        {
            changed = true;
            field = p.id + ":note";
        }
        tooltip("Your note: type to change it; it is saved as you type");
        return changed;
    }

    // one line of a spot's list: a click shows that part of the walk; the pass that measured the point clicked is named
    void pass_line(const Session &session, const ScenePlace &p, double from_s, double to_s, const std::string &more, PlaceRequest &request)
    {
        const bool measured = p.time_s && *p.time_s >= from_s && *p.time_s <= to_s;
        ImGui::PushID(static_cast<int>(1000.0 * (from_s - session.start_s)));
        if (ImGui::Selectable((from_to(session, from_s, to_s) + more + (measured ? "   measured it" : "")).c_str()))
            request.go_to_pass = PassAt{from_s, to_s};
        ImGui::PopID();
        tooltip(measured ? "The pass that measured the point you clicked: show it in the view" : "Show this pass in the view");
    }

    // a spot's passes from the trajectory alone (10.4, D35), as long as its points are not all loaded
    void passes_near_list(const Look &look, const Session &session, const ScenePlace &p, const SpotAnalysis &analysis, double near_m, PlaceRequest &request)
    {
        small_text(look.fonts, look.theme.muted, "Passed within " + std::to_string(static_cast<int>(near_m + 0.5)) + " m (from the trajectory alone):");
        for (const std::array<double, 2> &pass : analysis.passes)
            pass_line(session, p, pass[0], pass[1], "", request);
    }

    // the pass's colour; a click opens the picker (10.5b, the user 2026-12-23). True while another one is picked.
    bool pass_swatch(std::size_t pass, Colour &colour)
    {
        ImGui::PushID(static_cast<int>(pass));
        const bool picked = ImGui::ColorEdit3("##pass colour", &colour.r, ImGuiColorEditFlags_NoInputs | ImGuiColorEditFlags_NoLabel | ImGuiColorEditFlags_NoTooltip | ImGuiColorEditFlags_NoOptions);
        ImGui::PopID();
        tooltip("Click to choose another colour for this pass; it is saved with the spot");
        ImGui::SameLine();
        return picked;
    }

    // how far around the spot the passes are looked for, followed as it is dragged; true when it was let go at another
    // value (saved once, one undo step)
    bool radius_slider(const Look &look, SpotAnalysis &analysis, float most_m)
    {
        small_text(look.fonts, look.theme.muted, "Looks for points around the spot up to:"); // not the scanner's distance (the user, 2026-12-25)
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
        ImGui::SliderFloat("##radius", &analysis.radius_m, 0.1f, std::max(most_m, 0.1f), "%.2f m", ImGuiSliderFlags_AlwaysClamp);
        const bool changed = ImGui::IsItemDeactivatedAfterEdit();
        tooltip("How far around the spot its points are looked for, to find the passes that measured it; the scanner may have been much farther away. A doubled wall needs both of its images inside. The points of a spot are loaded as far as Settings, \"Detail around a spot\", says");
        return changed;
    }

    // the passes that measured the spot (10.5, D39), then the times the walk was near without measuring it
    void passes_seen_list(const Look &look, const Session &session, ScenePlace &p, SpotAnalysis &analysis, const SpotSeen &seen, std::size_t k, const PlacesView &places, PlaceRequest &request)
    {
        const std::vector<SpotPass> &passes = seen.passes.seen;
        request.places_changed |= radius_slider(look, analysis, places.spot_detail_m);
        small_text(look.fonts, look.theme.muted, passes.empty() ? "No pass measured it:" : passes.size() == 1 ? "Measured in 1 pass:" : "Measured in " + std::to_string(passes.size()) + " passes:");
        if (seen.radius_m < analysis.radius_m)
        {
            char loaded[96];
            std::snprintf(loaded, sizeof(loaded), "Its points are loaded only within %.2f m: looked no farther.", seen.radius_m);
            note(look.theme, look.fonts, Note::Warning, loaded);
        }
        const bool coloured = places.by_pass == k;
        std::vector<Colour> colours = coloured ? colours_of_passes(p, passes, look.theme) : std::vector<Colour>();
        for (std::size_t n = 0; n < passes.size(); n++)
        {
            if (coloured && pass_swatch(n, colours[n]))
            {
                pick_pass_colour(p, passes[n], colours[n]);
                request.places_changed = true;
                request.edited_field = p.id + ":colour" + std::to_string(n);
            }
            pass_line(session, p, passes[n].from_s, passes[n].to_s, ", " + std::to_string(passes[n].points) + " points", request);
        }
        bool on = coloured;
        if (!passes.empty() && ImGui::Checkbox("Colour by pass", &on))
            request.colour_by_pass = k;
        if (!passes.empty())
            tooltip("Draws the points loaded around this spot in the colour of the pass they came from, and the part of the trajectory where you walked during that pass; the rest keeps its colours");
        if (!seen.near_only.empty())
            small_text(look.fonts, look.theme.muted, "Near, but nothing measured there:");
        for (const std::array<double, 2> &range : seen.near_only)
            pass_line(session, p, range[0], range[1], "", request);
        for (const std::array<double, 2> &range : seen.no_cloud)
            note(look.theme, look.fonts, Note::Error, "No cloud saved for " + from_to(session, range[0], range[1]) + ".");
    }

    // a spot's passes, and what the run recorded where the user marked
    void mark_neighbourhood(const Look &look, const Session &session, ScenePlace &p, std::size_t k, const PlacesView &places, PlaceRequest &request)
    {
        static const std::vector<CardLine> none;
        const std::vector<CardLine> &card = places.card ? places.card(k) : none;
        if (const std::string why = not_judged(session, p); !why.empty())
            small_text(look.fonts, look.theme.muted, why);
        if (p.analysis && k < places.seen.size() && places.seen[k].complete)
            passes_seen_list(look, session, p, *p.analysis, places.seen[k], k, places, request);
        else if (p.analysis)
            passes_near_list(look, session, p, *p.analysis, places.spot_near_m, request);
        // what a person needs to know of the run there (10.6, D40); its numbers are in the files, for who fixes it
        for (const CardLine &line : card)
            if (line.warning)
                note(look.theme, look.fonts, Note::Warning, line.text);
            else
                small_text(look.fonts, look.theme.text, line.text);
    }

    // the points of a place's ranges loaded in the scene
    std::size_t loaded_points(const Session &session, const ScenePlace &p)
    {
        std::size_t n = 0;
        for (const SectionCloud &s : session.sections())
            if (std::find(p.full_density.begin(), p.full_density.end(), s.id) != p.full_density.end())
                n += s.points.size();
        return n;
    }

    // what its full density is doing (10.4d, the user: "i'm not even sure if it was done")
    void density_line(const Look &look, const Session &session, const ScenePlace &p, const PlaceDensity &d, std::size_t k, bool held, PlaceRequest &request)
    {
        const Theme &t = look.theme;
        const char *what = p.spot ? "Its passes" : "Its points";
        if (p.unloaded)
            small_text(look.fonts, t.muted, std::string(what) + " are unloaded (the eye loads them again).");
        else if (d.reading + d.asked > 0 && held)
            note(t, look.fonts, Note::Info, std::string(what) + " wait for scan processing.");
        else if (d.reading + d.asked > 0)
            note(t, look.fonts, Note::Info, "Loading at full density" + (d.ranges > 1 ? ": " + std::to_string(d.shown + d.hidden) + " of " +
                                                                                           std::to_string(d.ranges) + " passes done" : std::string()) +
                                                 "...");
        else if (d.no_memory + d.failed > 0)
        {
            note(t, look.fonts, d.no_memory > 0 ? Note::Warning : Note::Error, d.no_memory > 0 ? "Not loaded: not enough free memory (see the log)." : "Could not be read (see the log).");
            if (ImGui::SmallButton("Try again"))
                request.reload_place = k;
        }
        else if (d.hidden > 0 && d.hidden == d.ranges)
            small_text(look.fonts, t.muted, "Hidden: " + point_count_text(loaded_points(session, p)) + " points in memory, not drawn.");
        else if (d.ranges > 0 && d.shown + d.hidden == d.ranges)
            small_text(look.fonts, t.muted, "Loaded: " + point_count_text(loaded_points(session, p)) + " points at full density.");
    }

    // the box's right-click menu (10.4d): show or hide, unload or load again
    void density_menu(const ScenePlace &p, std::size_t k, PlaceRequest &request)
    {
        if (!(p.analysis || p.end_time_s) || !ImGui::BeginPopupContextWindow("##density"))
            return;
        density_items(p.hidden, p.unloaded, k, request);
        ImGui::EndPopup();
    }

    void place_box(const Look &look, const Session &session, ScenePlace &p, std::size_t k, const PlacesView &places, PlaceRequest &request)
    {
        const bool selected = places.selected == k;
        const PlaceDensity d = k < places.density.size() ? places.density[k] : PlaceDensity{};
        ImGui::PushID(p.id.c_str());
        ImGui::PushStyleColor(ImGuiCol_Border, vec4(selected ? look.theme.accent : look.theme.muted));
        if (ImGui::BeginChild("##box", ImVec2(-1.0f, 0.0f), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY))
        {
            bool &open = *ImGui::GetStateStorage()->GetBoolRef(ImGui::GetID("##open"), false);
            box_header(look, p, k, selected, open, request);
            if (!open)
                closed_title(look, p, open);
            else
            {
                if (open_fields(look, p, request.edited_field))
                    request.places_changed = true;
                if (!p.merging())
                    mark_neighbourhood(look, session, p, k, places, request);
            }
            density_line(look, session, p, d, k, places.reading_held, request);
            density_menu(p, k, request);
        }
        ImGui::EndChild();
        ImGui::PopStyleColor();
        ImGui::PopID();
    }

    // a deletion's line, and undo and redo (10.4, D35: undo instead of a confirmation)
    void undo_line(const Look &look, const PlacesView &places, PlaceRequest &request)
    {
        if (!places.deleted.empty())
        {
            note(look.theme, look.fonts, Note::Info, places.deleted + ".");
            ImGui::SameLine();
        }
        ImGui::PushFont(look.fonts.text, small_text_size);
        ImGui::BeginDisabled(!places.can_undo);
        if (ImGui::SmallButton("Undo"))
            request.undo = true;
        ImGui::EndDisabled();
        tooltip("Take back the last change of the places (Ctrl+Z, outside a text field; the keys can be changed in Settings)");
        ImGui::SameLine();
        ImGui::BeginDisabled(!places.can_redo);
        if (ImGui::SmallButton("Redo"))
            request.redo = true;
        ImGui::EndDisabled();
        tooltip("Do again what was taken back (Ctrl+Y)");
        ImGui::PopFont();
    }

    std::string point_count_text(std::size_t points)
    {
        if (points < 1000000) // a spot's few thousand are not "0.0 M" (the user, 2026-12-23)
            return std::to_string(points);
        char text[32];
        std::snprintf(text, sizeof(text), "%.1f M", static_cast<double>(points) / 1e6);
        return text;
    }

    // the section being read, its chunk files with a bar (10.4d), and what is hidden; what goes wrong is in the log
    void full_density_line(const Look &look, const FullDensityState &state)
    {
        if (state.reading)
        {
            const float share = state.chunks ? static_cast<float>(state.chunks_done) / static_cast<float>(state.chunks) : -1.0f;
            const std::string line = "Loading at full density: chunk file " + std::to_string(std::min(state.chunks_done + 1, state.chunks)) +
                                     " of " + std::to_string(state.chunks);
            progress_bar(share, line.c_str());
        }
        if (state.hidden > 0)
            small_text(look.fonts, look.theme.muted, std::to_string(state.hidden) + (state.hidden == 1 ? " section hidden" : " sections hidden") + " (" +
                                                         point_count_text(state.hidden_points) + " points in memory, not drawn).");
    }

    // a place being exported (10.6h), or how many wait for the run to end (10.6k)
    void export_line(const Look &look, const PlaceExporter::Progress &exporting)
    {
        if (exporting.held > 0)
            note(look.theme, look.fonts, Note::Info, (exporting.held == 1 ? std::string("An export waits") : std::to_string(exporting.held) + " exports wait") + " for scan processing.");
        if (!exporting.running)
            return;
        const bool writing = exporting.chunks > 0 && exporting.chunks_done == exporting.chunks;
        const float share = exporting.chunks ? static_cast<float>(exporting.chunks_done) / static_cast<float>(exporting.chunks) : -1.0f;
        const std::string line = "Exporting " + exporting.name + (writing ? ": writing the file" : ": chunk file " + std::to_string(exporting.chunks_done + 1) + " of " + std::to_string(exporting.chunks));
        progress_bar(share, line.c_str());
    }

    // under the boxes: how to mark, a section being marked, the found places to bring back, a save error
    void list_footer(const Look &look, const PlacesView &places, PlaceRequest &request)
    {
        const Theme &t = look.theme;
        if (!places.section_from_s)
            small_text(look.fonts, t.muted, "Right-click a node of the trajectory to mark a place or a section, or a point of the cloud to mark a spot; right-click a marked section to delete it.");
        else
        {
            note(t, look.fonts, Note::Info, "Section from " + clock_text(*places.section_from_s) + ": right-click its last node on the trajectory, \"End the section here\".");
            if (icon_button(t, "Cancel the section", Icon::None, ImGui::GetContentRegionAvail().x))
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
        full_density_line(look, places.full_density);
        export_line(look, places.exporting);
        undo_line(look, places, request);
        if (!places.save_error.empty())
            note(t, look.fonts, Note::Error, "Not saved: " + utf8(places.save_error));
        small_text(look.fonts, t.muted, "Places to check are investigation triggers from the run's own readings, not a verdict on the map; the list and your notes are saved in the result folder.");
    }
}

// the boxes are in the run panel itself, which scrolls (the user, 2026-12-16: a list of its own scrolled even for one box)
void places_list(const Look &look, Session &shown, const PlacesView &places, PlaceRequest &request)
{
    ImGui::TextUnformatted(("Places to check (" + std::to_string(shown.places.size()) + ")").c_str());
    if (shown.places.empty() && !shown.places_note.empty())
        small_text(look.fonts, look.theme.muted, shown.places_note);
    if (places.opening)
        note(look.theme, look.fonts, Note::Info, "Another result is being opened: this list can't be changed meanwhile.");
    ImGui::BeginDisabled(places.opening);
    for (std::size_t k = 0; k < shown.places.size(); k++)
        place_box(look, shown, shown.places[k], k, places, request);
    list_footer(look, places, request);
    ImGui::EndDisabled();
}

MarksMenuChoice marks_menu_popup(const MarksMenu &menu)
{
    MarksMenuChoice choice;
    PlaceRequest &chosen = choice.marks;
    if (!ImGui::BeginPopup(marks_menu_id))
        return choice;
    if (menu.on_cloud && ImGui::MenuItem("Mark a spot..."))
        choice.placing = PlacingFor::Spot;
    if (menu.on_cloud)
    {
        if (ImGui::MenuItem("Mark a tie point..."))
            choice.placing = PlacingFor::MergingSpot;
        tooltip("A rock or a corner that another result shows too: two of them in each result place one cloud in the other (Point cloud, Merge cloud...). dMapper uses the surfaces around it, so it need not be the exact same point");
    }
    if (menu.start)
    {
        // no "Mark a place here" (the user, 2026-12-17): a spot or a section marks it with its full density
        chosen.start_section = ImGui::MenuItem("Start a section here");
    }
    if (menu.finish)
    {
        if (!menu.on_cloud)
            chosen.end_section = ImGui::MenuItem("End the section here", nullptr, false, menu.end_allowed);
        chosen.cancel_section = ImGui::MenuItem("Cancel the section");
    }
    ImGui::Separator();
    if (!menu.on_cloud)
        choice.rotation_at_node = ImGui::MenuItem("Rotation point here");
    else if (ImGui::MenuItem("Place the rotation point..."))
        choice.placing = PlacingFor::RotationPoint;
    if (menu.delete_section)
    {
        ImGui::Separator();
        density_items(menu.section_hidden, menu.section_unloaded, *menu.delete_section, chosen); // as from its box
        if (ImGui::MenuItem(("Delete section " + std::to_string(*menu.delete_section + 1)).c_str()))
            chosen.delete_place = menu.delete_section;
    }
    ImGui::EndPopup();
    return choice;
}
