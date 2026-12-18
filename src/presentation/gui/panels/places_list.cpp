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
        return p.spot ? "   spot, marked by you" : p.end_time_s ? "   section, marked by you" : p.added ? "   added by you" : "   found by the run";
    }

    std::string million(std::size_t points); // below

    // a spot's or a section's full density in a menu (10.4d): show or hide, unload or load again
    void density_items(bool hidden, bool unloaded, std::size_t k, PlaceRequest &request)
    {
        if (!unloaded && ImGui::MenuItem(hidden ? "Show the points" : "Hide the points"))
            (hidden ? request.show_place : request.hide_place) = k;
        if (ImGui::MenuItem(unloaded ? "Load the points" : "Unload the points"))
            (unloaded ? request.reload_place : request.unload_place) = k;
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
        tooltip(open ? "Close the box" : "Open the box: the title, what you saw and your note");
        ImGui::SameLine();
        ImGui::BeginDisabled(!p.located);
        if (icon_only_button(t, "##go", Icon::Target))
            request.go_to_place = k;
        ImGui::EndDisabled();
        tooltip(p.located ? "Show it in the view" : "Its windows have no node in the trajectory: it can't be shown");
        ImGui::SameLine();
        ImGui::AlignTextToFramePadding();
        ImGui::PushStyleColor(ImGuiCol_Text, vec4(selected ? t.accent : t.muted));
        const bool dense = p.spot || p.end_time_s;
        const float icons = dense ? 2.0f : 1.0f;
        const float width = ImGui::GetContentRegionAvail().x - icons * (ImGui::GetFrameHeight() + ImGui::GetStyle().ItemSpacing.x);
        if (ImGui::Selectable((std::to_string(k + 1) + kind_of(p)).c_str(), false, ImGuiSelectableFlags_None, ImVec2(width, 0.0f)) && p.located)
            request.go_to_place = k;
        ImGui::PopStyleColor();
        ImGui::SameLine();
        if (dense)
            density_eye(look, p, k, request);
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
            if (ImGui::Selectable("Not chosen", p.symptom.empty()) && !p.symptom.empty())
            {
                p.symptom.clear();
                changed = true;
            }
            tooltip("Nothing chosen yet");
            for (const std::string &symptom : place_symptoms())
            {
                if (ImGui::Selectable(symptom.c_str(), p.symptom == symptom) && p.symptom != symptom)
                {
                    p.symptom = symptom;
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
        tooltip("The place's title: type to change it; it is saved as you type");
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

    // a spot's passes (10.4, D35): each its times, the one that measured the spot named; a click goes there
    void spot_passes_list(const Look &look, const Session &session, const ScenePlace &p, std::size_t k, double near_m, PlaceRequest &request)
    {
        small_text(look.fonts, look.theme.muted, "Passed within " + std::to_string(static_cast<int>(near_m + 0.5)) + " m (from the trajectory alone):");
        for (std::size_t n = 0; n < p.passes.size(); n++)
        {
            const std::array<double, 2> &pass = p.passes[n];
            const bool measured = p.time_s && *p.time_s >= pass[0] && *p.time_s <= pass[1];
            const std::string text = clock_text(pass[0] - session.start_s) + " to " + clock_text(pass[1] - session.start_s) + (measured ? "   measured it" : "");
            ImGui::PushID(static_cast<int>(n));
            if (ImGui::Selectable(text.c_str()))
                request.go_to_pass = std::array<std::size_t, 2>{k, n};
            ImGui::PopID();
            tooltip(measured ? "The pass whose window measured the point you clicked: show it in the view" : "Show this pass in the view");
        }
    }

    // what the run found where the user marked, and a spot's passes
    void mark_neighbourhood(const Look &look, const Session &session, const ScenePlace &p, std::size_t k, double near_m, PlaceRequest &request)
    {
        const std::string found = found_at_mark(session, k);
        if (!found.empty())
            small_text(look.fonts, look.theme.muted, found);
        if (p.spot)
            spot_passes_list(look, session, p, k, near_m, request);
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
    void density_line(const Look &look, const Session &session, const ScenePlace &p, const PlaceDensity &d, std::size_t k, PlaceRequest &request)
    {
        const Theme &t = look.theme;
        const char *what = p.spot ? "Its passes" : "Its points";
        if (p.unloaded)
            small_text(look.fonts, t.muted, std::string(what) + " are unloaded (the eye loads them again).");
        else if (d.reading + d.asked > 0)
            small_text(look.fonts, t.accent, "Loading at full density" + (d.ranges > 1 ? ": " + std::to_string(d.shown + d.hidden) + " of " +
                                                                                           std::to_string(d.ranges) + " passes done" : std::string()) +
                                                 "...");
        else if (p.show_refused == SectionFit::NeedsConsent || d.waiting > 0)
        {
            small_text(look.fonts, t.warning, "Waits: with it the full density goes over what this computer draws smoothly.");
            if (ImGui::SmallButton("Show it, thin the rest"))
            {
                request.show_anyway = true;
                if (p.hidden)
                    request.show_place = k;
                else
                    request.load_over_limit = true;
            }
            tooltip("The rest of the cloud is drawn thinner while it is shown, and comes back when sections are hidden or removed");
        }
        else if (p.show_refused == SectionFit::NoRoom || d.no_room > 0)
            small_text(look.fonts, t.warning, "No room even with the rest of the cloud at its coarsest: hide or remove another section.");
        else if (d.hidden > 0 && d.hidden == d.ranges)
            small_text(look.fonts, t.muted, "Hidden: " + million(loaded_points(session, p)) + " points in memory, not drawn.");
        else if (d.ranges > 0 && d.shown + d.hidden == d.ranges)
            small_text(look.fonts, t.ok, "Loaded: " + million(loaded_points(session, p)) + " points at full density.");
    }

    // the box's right-click menu (10.4d): show or hide, unload or load again
    void density_menu(const ScenePlace &p, std::size_t k, PlaceRequest &request)
    {
        if (!(p.spot || p.end_time_s) || !ImGui::BeginPopupContextWindow("##density"))
            return;
        density_items(p.hidden, p.unloaded, k, request);
        ImGui::EndPopup();
    }

    void place_box(const Look &look, const Session &session, ScenePlace &p, const PlaceDensity &d, std::size_t k, bool selected,
                   double near_m, PlaceRequest &request)
    {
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
                mark_neighbourhood(look, session, p, k, near_m, request);
            }
            density_line(look, session, p, d, k, request);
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
            small_text(look.fonts, look.theme.accent, places.deleted + ".");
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

    std::string million(std::size_t points)
    {
        char text[32];
        std::snprintf(text, sizeof(text), "%.1f M", static_cast<double>(points) / 1e6);
        return text;
    }

    // the full density over its limit (the user, 2026-12-17): said before anything is thinned, loaded only when agreed
    void full_density_line(const Look &look, const FullDensityState &state, PlaceRequest &request)
    {
        const Theme &t = look.theme;
        // the sections' limit is what the graphics card draws within a frame, measured while the cloud is drawn (10.6e)
        if (!state.measured)
            small_text(look.fonts, t.muted, "Marked sections load once the view has measured what this computer draws within a frame: "
                                            "that needs the cloud shown (Cloud in the toolbar).");
        // a section being read (10.4d): its chunk files with a bar
        if (state.reading != 0)
        {
            const float share = state.chunks ? static_cast<float>(state.chunks_done) / static_cast<float>(state.chunks) : -1.0f;
            const std::string line = "Loading at full density: chunk file " + std::to_string(std::min(state.chunks_done + 1, state.chunks)) +
                                     " of " + std::to_string(state.chunks);
            progress_bar(share, line.c_str());
        }
        if (state.hidden > 0)
            small_text(look.fonts, t.muted, std::to_string(state.hidden) + (state.hidden == 1 ? " section hidden" : " sections hidden") + " (" +
                                                million(state.hidden_points) + " points in memory, not drawn).");
        if (state.waiting > 0)
        {
            small_text(look.fonts, t.warning,
                       std::to_string(state.waiting) + (state.waiting == 1 ? " marked section waits" : " marked sections wait") + " (" +
                           million(state.waiting_points) + " points): with them the full density goes over its limit of " +
                           million(state.limit) + ". Loading them draws the rest of the cloud thinner until sections are removed.");
            if (icon_button(t, "Load them, thin the rest", Icon::None, ImGui::GetContentRegionAvail().x))
                request.load_over_limit = true;
            tooltip("The overview gets coarser so that it and the marked sections still draw smoothly; it comes back to its "
                    "density when the marked sections are back within the limit (what this computer draws within a frame "
                    "with the whole overview, measured)");
        }
        else if (state.over_limit && state.loaded_points > state.limit)
            small_text(look.fonts, t.muted, "Full density over its limit (" + million(state.loaded_points) + " of " + million(state.limit) +
                                                " points): the rest of the cloud is drawn thinner until sections are removed.");
        if (state.no_room > 0)
            small_text(look.fonts, t.error, std::to_string(state.no_room) + (state.no_room == 1 ? " marked section is" : " marked sections are") +
                                                " not loaded: no room left even with the rest of the cloud at its coarsest. Remove a "
                                                "marked section, or lower the detail around spots or the marked points in Settings (the "
                                                "waiting ones are then read again).");
        if (!state.read_error.empty()) // the threading check of 2026-12-17: shown only in the log before
            small_text(look.fonts, t.error, "A marked section could not be read: " + utf8(state.read_error));
    }

    // under the boxes: how to mark, a section being marked, the found places to bring back, a save error
    void list_footer(const Look &look, const PlacesView &places, PlaceRequest &request)
    {
        const Theme &t = look.theme;
        if (!places.section_from_s)
            small_text(look.fonts, t.muted, "Right-click a node of the trajectory to mark a place or a section, or a point of the cloud to mark a spot; right-click a marked section to delete it.");
        else
        {
            small_text(look.fonts, t.accent, "Section from " + clock_text(*places.section_from_s) + ": right-click its last node on the trajectory, \"End the section here\".");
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
        full_density_line(look, places.full_density, request);
        undo_line(look, places, request);
        if (!places.save_error.empty())
            small_text(look.fonts, t.error, "Not saved: " + utf8(places.save_error));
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
        small_text(look.fonts, look.theme.accent, "Another result is being opened: this list can't be changed meanwhile.");
    ImGui::BeginDisabled(places.opening);
    for (std::size_t k = 0; k < shown.places.size(); k++)
        place_box(look, shown, shown.places[k], k < places.density.size() ? places.density[k] : PlaceDensity{}, k, places.selected == k,
                      places.spot_near_m, request);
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
