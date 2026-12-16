#include "place_marks.h"

#include "clock_text.h"
#include "gui_view_model.h"
#include "run_view.h"

#include <algorithm>

MarksMenu marks_menu(const Session &session, std::optional<std::size_t> section_from, std::size_t node)
{
    MarksMenu menu;
    menu.start = !section_from;
    menu.finish = section_from.has_value();
    menu.end_allowed = section_from && *section_from != node;
    menu.delete_section = section_at_node(session, node);
    return menu;
}

void PlaceMarks::forget()
{
    selected_.reset();
    section_from_.reset();
    save_error_.clear();
    unsaved_ = false;
    next_retry_ = -1.0;
}

PlacesView PlaceMarks::view(const Session &session, bool result_shown)
{
    if (selected_ && *selected_ >= session.places.size())
        selected_.reset(); // another result
    if (section_from_ && *section_from_ >= session.nodes().size())
        section_from_.reset();
    PlacesView v;
    v.result_shown = result_shown;
    v.found_missing = missing_found_places(session);
    v.selected = selected_;
    if (section_from_)
        v.section_from_s = session.nodes()[*section_from_].time_s;
    v.save_error = save_error_.empty() ? session.places_file_problem : save_error_;
    return v;
}

bool PlaceMarks::apply(const PlaceRequest &request, Session &session, std::optional<std::size_t> picked, GuiViewModel &view_model)
{
    bool changed = request.places_changed;
    if (request.delete_place && *request.delete_place < session.places.size())
        changed |= delete_place(*request.delete_place, session, view_model);
    if (request.add_place)
        changed |= add_place(session, picked);
    if (request.restore_found_places)
        changed |= restore_found_places(session) > 0;
    changed |= section(request, session, picked);
    if (changed)
    {
        save_now(session, view_model);
        next_retry_ = -1.0;
    }
    return changed || request.start_section || request.cancel_section;
}

bool PlaceMarks::delete_place(std::size_t k, Session &session, GuiViewModel &view_model)
{
    view_model.drop_section(session.places[k].full_density); // its full density goes with it
    session.places.erase(session.places.begin() + static_cast<std::ptrdiff_t>(k));
    if (selected_ && *selected_ == k)
        selected_.reset();
    else if (selected_ && *selected_ > k)
        *selected_ -= 1;
    return true;
}

bool PlaceMarks::add_place(Session &session, std::optional<std::size_t> picked)
{
    if (!picked || !add_place_at(session, *picked, "Place at " + clock_text(session.nodes()[*picked].time_s)))
        return false;
    selected_ = session.places.size() - 1;
    return true;
}

// a section (10.4): its first node kept until its last is picked
bool PlaceMarks::section(const PlaceRequest &request, Session &session, std::optional<std::size_t> picked)
{
    if (request.start_section && picked)
        section_from_ = picked;
    if (request.cancel_section)
        section_from_.reset();
    if (!request.end_section || !section_from_ || !picked)
        return false;
    const std::size_t a = std::min(*section_from_, *picked), b = std::max(*section_from_, *picked);
    if (!add_section(session, a, b, "Section " + clock_text(session.nodes()[a].time_s) + " to " + clock_text(session.nodes()[b].time_s)))
        return false;
    selected_ = session.places.size() - 1;
    section_from_.reset();
    return true;
}

// a new mark, and the saved ones when the result opens (design D28; the user, 2026-12-16); one asked while full density
// was off or a run went, which got no number, is asked again until it gets one
void PlaceMarks::ask_full_density(Session &session, GuiViewModel &view_model)
{
    for (ScenePlace &p : session.places)
        if (p.end_time_s && p.time_s && p.full_density == 0)
            p.full_density = view_model.load_section(*p.time_s, *p.end_time_s, session.result_number);
}

bool PlaceMarks::retry_save(Session &session, GuiViewModel &view_model, double now)
{
    if (!unsaved_)
        return false;
    if (next_retry_ < 0.0)
    {
        next_retry_ = now + 2.0;
        return true;
    }
    if (now < next_retry_)
        return true;
    save_now(session, view_model);
    next_retry_ = unsaved_ ? now + 2.0 : -1.0;
    return unsaved_;
}

void PlaceMarks::leave(Session &session, GuiViewModel &view_model)
{
    flush_save(session, view_model);
    forget();
}

void PlaceMarks::flush_save(Session &session, GuiViewModel &view_model)
{
    if (unsaved_)
        save_now(session, view_model);
}

void PlaceMarks::save_now(Session &session, GuiViewModel &view_model)
{
    save_error_ = view_model.save_place_notes(place_notes_of(session), session.result_number);
    unsaved_ = !save_error_.empty() && !view_model.place_notes_refused();
}

void PlaceMarks::go_to(std::size_t k, Session &session, GuiViewModel &view_model)
{
    selected_ = k;
    ScenePlace &p = session.places[k];
    if (p.full_density == 0)
        return;
    // looked at: the last to go at the limit; one that went at the limit loads again (master review of 606386d4)
    if (view_model.section_wanted(p.full_density))
        view_model.use_section(p.full_density);
    else
        p.full_density = 0; // asked again by ask_full_density
}
