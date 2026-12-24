#include "place_marks.h"

#include "clock_text.h"
#include "open_result.h"
#include "place_report.h"
#include "run_view.h"

#include <run_reporting.h>

#include <algorithm>
#include <cmath>
#include <string_view>
#include <utility>

MarksMenu marks_menu(const Session &session, std::optional<std::size_t> section_from, std::size_t node)
{
    MarksMenu menu;
    menu.start = !section_from;
    menu.finish = section_from.has_value();
    menu.end_allowed = section_from && *section_from != node;
    menu.delete_section = section_at_node(session, node);
    if (menu.delete_section)
    {
        menu.section_hidden = session.places[*menu.delete_section].hidden;
        menu.section_unloaded = session.places[*menu.delete_section].unloaded;
    }
    return menu;
}

MarksMenu PlaceMarks::menu(const Session &session) const
{
    if (!menu_on_cloud_)
        return marks_menu(session, section_from_, menu_node_);
    MarksMenu m;
    m.on_cloud = true;
    m.finish = section_from_.has_value(); // only Cancel: a section ends on a node
    return m;
}

namespace
{
    // the windows a place covers (indices into Session::windows): a spot those of its passes, others their own
    std::vector<std::array<std::size_t, 2>> windows_of(const Session &session, const ScenePlace &p)
    {
        if (!p.spot)
            return {{p.first_window, p.last_window}};
        std::vector<std::array<std::size_t, 2>> windows;
        for (const std::array<double, 2> &pass : p.passes)
        {
            const std::optional<std::size_t> a = node_at_time(session, pass[0]), b = node_at_time(session, pass[1]);
            if (a && b)
                windows.push_back({session.nodes()[*a].window, session.nodes()[*b].window});
        }
        return windows;
    }

    bool overlap(const std::vector<std::array<std::size_t, 2>> &windows, const ScenePlace &found)
    {
        return std::any_of(windows.begin(), windows.end(), [&](const std::array<std::size_t, 2> &w) {
            return w[0] <= found.last_window && found.first_window <= w[1];
        });
    }

    // a found place by its number in the list, or by its title when it was deleted from the list
    std::string found_name(const Session &session, const ScenePlace &found)
    {
        for (std::size_t k = 0; k < session.places.size(); k++)
            if (session.places[k].id == found.id)
                return "place " + std::to_string(k + 1);
        return "\"" + found.title + "\" (deleted from the list)";
    }
}

CardLine found_at_mark(const Session &session, std::size_t k, const std::vector<CardLine> &card)
{
    if (k >= session.places.size())
        return {};
    const ScenePlace &p = session.places[k];
    if (!p.spot && !p.end_time_s)
        return {};
    if (session.found_places.empty() && !session.places_note.empty())
        return {"Not judged: " + session.places_note};
    const std::vector<std::array<std::size_t, 2>> windows = windows_of(session, p);
    std::string names;
    for (const ScenePlace &found : session.found_places)
        if (overlap(windows, found))
            names += (names.empty() ? "" : ", ") + found_name(session, found);
    if (names.empty())
        return {warns(card) ? "" : "No automatic warning here"};
    return {"Found here too: " + names, true};
}

namespace
{
    // a list as the undo stack keeps it: what is saved, not what is loaded
    std::vector<ScenePlace> without_ranges(std::vector<ScenePlace> places)
    {
        for (ScenePlace &p : places)
        {
            p.full_density.clear();
            p.hidden = p.unloaded = false; // the window's choice, not the list's
        }
        return places;
    }
}

void PlaceMarks::forget()
{
    menu_on_cloud_ = false;
    undo_.clear();
    redo_.clear();
    before_.clear();
    tracked_result_ = 0;
    last_field_.clear();
    deleted_.clear();
    selected_.reset();
    section_from_.reset();
    save_error_.clear();
    unsaved_ = false;
    next_retry_ = -1.0;
    seen_.clear();
    cards_.clear();
    reported_.reset();
    by_pass_.clear();
}

const std::vector<CardLine> &PlaceMarks::card(const Session &session, const std::shared_ptr<const SavedResult> &result, std::uint64_t result_number, std::size_t k)
{
    static const std::vector<CardLine> none;
    if (!result || result_number != session.result_number || k >= session.places.size()) // the list may still be the result's before
        return none;
    const ScenePlace &p = session.places[k];
    return cards_.of(session, *result, p, p.spot ? seen_.of(session, p) : SpotSeen());
}

PlacesView PlaceMarks::view(const Session &session, bool result_shown, bool opening)
{
    opening_ = opening;
    if (session.result_number != tracked_result_) // another result's list: the steps start here
    {
        undo_.clear();
        redo_.clear();
        last_field_.clear();
        deleted_.clear();
        before_ = without_ranges(session.places);
        tracked_result_ = session.result_number;
    }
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
    v.spot_near_m = spot_near_m_;
    for (std::size_t k = 0; k < session.places.size(); k++)
    {
        const ScenePlace &p = session.places[k];
        v.seen.push_back(p.spot ? seen_.of(session, p) : SpotSeen());
        if (p.spot && p.id == by_pass_)
            v.by_pass = k;
    }
    v.deleted = deleted_;
    v.can_undo = !undo_.empty();
    v.can_redo = !redo_.empty();
    v.opening = opening;
    return v;
}

bool PlaceMarks::apply(const PlaceRequest &request, Session &session, std::optional<std::size_t> picked, OpenResult &opened)
{
    if (opening_)
        return false; // another result is being read
    if (request.undo || request.redo)
        return undo_redo(request, session, opened);
    const bool colour = toggle_colour(request, session);
    bool changed = request.places_changed;
    std::string deleted;
    if (request.delete_place && *request.delete_place < session.places.size())
    {
        deleted = "Place " + std::to_string(*request.delete_place + 1) + " deleted";
        changed |= delete_place(*request.delete_place, session, opened);
    }
    if (request.add_place)
        changed |= add_place(session, picked);
    if (request.add_spot)
        changed |= add_spot(session, *request.add_spot);
    if (request.restore_found_places)
        changed |= restore_found_places(session) > 0;
    changed |= section(request, session, picked);
    if (changed)
    {
        record_step(request.edited_field, session);
        deleted_ = deleted;
        save_now(session, opened);
        next_retry_ = -1.0;
    }
    return changed || request.start_section || request.cancel_section || colour;
}

bool PlaceMarks::toggle_colour(const PlaceRequest &request, const Session &session)
{
    if (!request.colour_by_pass || *request.colour_by_pass >= session.places.size())
        return false;
    const std::string &id = session.places[*request.colour_by_pass].id;
    by_pass_ = by_pass_ == id ? std::string() : id;
    return true;
}

namespace
{
    // a colour picked for this pass; its ends move a little with the radius
    bool is_of(const PassColour &picked, const SpotPass &pass)
    {
        constexpr double around_s = 0.5;
        return picked.time_s >= pass.from_s - around_s && picked.time_s <= pass.to_s + around_s;
    }
}

std::vector<Colour> colours_of_passes(const ScenePlace &spot, const std::vector<SpotPass> &passes, const Theme &theme)
{
    const std::array<Colour, pass_colour_count> first = pass_colours(theme);
    std::vector<Colour> colours;
    for (std::size_t k = 0; k < passes.size(); k++)
    {
        const auto own = std::find_if(spot.pass_colours.begin(), spot.pass_colours.end(), [&](const PassColour &c) { return is_of(c, passes[k]); });
        colours.push_back(own == spot.pass_colours.end() ? first[k % first.size()] : Colour{own->rgb[0] / 255.0f, own->rgb[1] / 255.0f, own->rgb[2] / 255.0f});
    }
    return colours;
}

void pick_pass_colour(ScenePlace &spot, const SpotPass &pass, const Colour &colour)
{
    // all of it: a wider radius can make one pass of two that each had a colour
    std::erase_if(spot.pass_colours, [&](const PassColour &c) { return is_of(c, pass); });
    const auto channel = [](float v) { return static_cast<int>(std::lround(255.0f * std::clamp(v, 0.0f, 1.0f))); };
    spot.pass_colours.push_back({0.5 * (pass.from_s + pass.to_s), {channel(colour.r), channel(colour.g), channel(colour.b)}});
}

const Colour *ColouredSpot::of_walk(float time_s) const
{
    for (std::size_t k = 0; k < walked.size(); k++)
        if (time_s >= walked[k][0] && time_s <= walked[k][1])
            return &pass_colours[k];
    return nullptr;
}

std::optional<ColouredSpot> PlaceMarks::coloured_spot(const Session &session, const Theme &theme)
{
    const auto spot = std::find_if(session.places.begin(), session.places.end(), [&](const ScenePlace &p) { return p.spot && p.id == by_pass_; });
    if (by_pass_.empty() || spot == session.places.end() || spot->hidden || spot->unloaded)
        return std::nullopt;
    const SpotSeen &seen = seen_.of(session, *spot);
    if (!seen.complete || seen.passes.seen.empty())
        return std::nullopt;
    ColouredSpot coloured;
    coloured.sections = spot->full_density;
    for (const double border : pass_borders(seen.passes.seen))
        coloured.borders.push_back(static_cast<float>(border - session.start_s));
    for (const SpotPass &pass : seen.passes.seen)
        coloured.walked.push_back({static_cast<float>(pass.from_s - session.start_s), static_cast<float>(pass.to_s - session.start_s)});
    coloured.pass_colours = colours_of_passes(*spot, seen.passes.seen, theme);
    return coloured;
}

void PlaceMarks::record_step(const std::string &field, const Session &session)
{
    if (field.empty() || field != last_field_)
    {
        undo_.push_back(std::move(before_));
        if (undo_.size() > undo_steps)
            undo_.erase(undo_.begin());
    }
    last_field_ = field;
    redo_.clear();
    before_ = without_ranges(session.places);
}

bool PlaceMarks::undo_redo(const PlaceRequest &request, Session &session, OpenResult &opened)
{
    std::vector<std::vector<ScenePlace>> &from = request.undo ? undo_ : redo_;
    std::vector<std::vector<ScenePlace>> &to = request.undo ? redo_ : undo_;
    if (from.empty())
        return false;
    to.push_back(without_ranges(session.places));
    std::vector<ScenePlace> places = std::move(from.back());
    from.pop_back();
    restore(std::move(places), session, opened);
    return true;
}

void PlaceMarks::restore(std::vector<ScenePlace> places, Session &session, OpenResult &opened)
{
    if (std::none_of(places.begin(), places.end(), [&](const ScenePlace &p) { return p.id == by_pass_; }))
        by_pass_.clear(); // as when it is deleted
    for (ScenePlace &p : places)
    {
        const auto now = std::find_if(session.places.begin(), session.places.end(), [&](const ScenePlace &q) { return q.id == p.id; });
        if (now != session.places.end() && section_ranges(*now) == section_ranges(p))
        {
            p.full_density = std::exchange(now->full_density, {}); // still there: its loaded ranges stay, as shown
            p.hidden = now->hidden;
            p.unloaded = now->unloaded;
        }
    }
    for (const ScenePlace &q : session.places)
        for (const std::uint64_t id : q.full_density)
            opened.drop_section(id); // gone, or with other ranges (the ones moved above are empty here)
    session.places = std::move(places);
    before_ = without_ranges(session.places);
    last_field_.clear();
    deleted_.clear();
    selected_.reset();
    section_from_.reset();
    save_now(session, opened);
    next_retry_ = -1.0;
}

bool PlaceMarks::delete_place(std::size_t k, Session &session, OpenResult &opened)
{
    for (const std::uint64_t id : session.places[k].full_density)
        opened.drop_section(id); // its full density goes with it
    if (session.places[k].id == by_pass_)
        by_pass_.clear(); // the next spot may get its id, not its colours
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

bool PlaceMarks::add_spot(Session &session, const SpotAt &spot)
{
    if (!add_spot_at(session, spot.position, spot.time_s, "Spot at " + clock_text(spot.time_s - session.start_s), spot_near_m_))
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

namespace
{
    // a spot's passes: only the points around the spot (the user, 2026-12-17; the radius the app setting's when read);
    // other places their whole time
    std::optional<Eigen::Vector3f> spot_of(const ScenePlace &p)
    {
        if (!p.spot)
            return std::nullopt;
        return p.centre;
    }
}

// a new mark, and the saved ones when the result opens (design D28; the user, 2026-12-16); one asked while full density
// was off or a run went, which got no number, is asked again until it gets one
void PlaceMarks::ask_full_density(Session &session, OpenResult &opened)
{
    for (ScenePlace &p : session.places)
    {
        const std::vector<std::array<double, 2>> ranges = section_ranges(p);
        p.full_density.resize(ranges.size(), 0);
        for (std::size_t k = 0; !p.unloaded && k < ranges.size(); k++)
            if (p.full_density[k] == 0)
                p.full_density[k] = opened.load_section(ranges[k][0], ranges[k][1], session.result_number, spot_of(p));
        // a range asked while its place is hidden joins hidden (10.4d: never drawn or judged meanwhile)
        for (const std::uint64_t id : p.full_density)
            if (p.hidden && id != 0)
            {
                const SectionStatus status = opened.section_status(id);
                if (status != SectionStatus::Hidden && status != SectionStatus::None)
                    opened.show_section(id, false);
            }
    }
}

std::vector<PlaceDensity> place_density(const Session &session, const OpenResult &opened)
{
    std::vector<PlaceDensity> all(session.places.size());
    for (std::size_t k = 0; k < session.places.size(); k++)
        for (const std::uint64_t id : session.places[k].full_density)
        {
            PlaceDensity &d = all[k];
            d.ranges++;
            switch (opened.section_status(id))
            {
            case SectionStatus::Asked: d.asked++; break;
            case SectionStatus::Reading: d.reading++; break;
            case SectionStatus::NoMemory: d.no_memory++; break;
            case SectionStatus::Failed: d.failed++; break;
            case SectionStatus::Shown: d.shown++; break;
            case SectionStatus::Hidden: d.hidden++; break;
            case SectionStatus::None: break;
            }
        }
    return all;
}

namespace
{
    // a title as a part of a file name: without what Windows refuses, not too long, whole UTF-8 characters only
    std::string file_name_part(const std::string &title)
    {
        constexpr std::size_t longest = 60;
        std::string name;
        for (const char c : title)
            name += static_cast<unsigned char>(c) < 32 || std::string_view("<>:\"/\\|?*").find(c) != std::string_view::npos ? '_' : c;
        if (name.size() > longest)
        {
            std::size_t end = longest;
            while (end > 0 && (static_cast<unsigned char>(name[end]) & 0xC0) == 0x80)
                end--;
            name.resize(end);
        }
        while (!name.empty() && (name.back() == ' ' || name.back() == '.'))
            name.pop_back();
        return name;
    }
}

std::optional<PlaceExport> export_of(const Session &session, std::size_t k, float spot_radius_m, const std::filesystem::path &result_folder)
{
    if (k >= session.places.size() || result_folder.empty())
        return std::nullopt;
    const ScenePlace &p = session.places[k];
    PlaceExport place;
    place.ranges = section_ranges(p);
    if (place.ranges.empty())
        return std::nullopt;
    if (const auto spot = spot_of(p))
        place.ball = SectionBall{*spot, spot_radius_m};
    place.result_folder = result_folder;
    place.name = "place " + std::to_string(k + 1);
    const std::string title = file_name_part(p.title);
    const std::string name = "place_" + std::to_string(k + 1) + (title.empty() ? "" : "_" + title) + ".laz";
    place.file = result_folder / std::filesystem::path(std::u8string(name.begin(), name.end()));
    return place;
}

void PlaceMarks::hide_place(ScenePlace &p, Session &session, OpenResult &opened)
{
    for (const std::uint64_t id : p.full_density)
    {
        opened.show_section(id, false);
        session.set_section_shown(id, false);
    }
    p.hidden = true;
}

void PlaceMarks::show_place(ScenePlace &p, Session &session, OpenResult &opened)
{
    for (const std::uint64_t id : p.full_density)
    {
        opened.show_section(id, true);
        session.set_section_shown(id, true);
    }
    p.hidden = false;
}

void PlaceMarks::unload_place(ScenePlace &p, OpenResult &opened)
{
    for (const std::uint64_t id : p.full_density)
        opened.drop_section(id); // the scene drops it with the view-model's next changes
    p.full_density.clear();
    p.unloaded = true;
    p.hidden = false;
}

void PlaceMarks::density(const PlaceRequest &request, Session &session, OpenResult &opened)
{
    const auto place = [&](const std::optional<std::size_t> &k) { return k && *k < session.places.size() ? &session.places[*k] : nullptr; };
    if (ScenePlace *p = place(request.hide_place))
        hide_place(*p, session, opened);
    if (ScenePlace *p = place(request.show_place))
        show_place(*p, session, opened);
    if (ScenePlace *p = place(request.unload_place))
        unload_place(*p, opened);
    if (ScenePlace *p = place(request.reload_place)) // unloaded before, or one that could not be loaded
    {
        unload_place(*p, opened);
        p->unloaded = false; // asked again by ask_full_density
    }
}

bool PlaceMarks::retry_save(Session &session, OpenResult &opened, double now)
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
    save_now(session, opened);
    next_retry_ = unsaved_ ? now + 2.0 : -1.0;
    return unsaved_;
}

void PlaceMarks::leave(Session &session, OpenResult &opened)
{
    const std::string lost = last_try(session, opened);
    if (!lost.empty())
        log_warning(opened.log()) << lost;
    forget();
}

std::string PlaceMarks::last_try(Session &session, OpenResult &opened)
{
    flush_save(session, opened);
    if (!unsaved_)
        return {};
    // always said, whatever was logged before (master review of 15fc9e81: the same reason was not logged again)
    return "result view: the places to check could not be saved before the view left them (" + save_error_ +
           "); the changes since the last save are lost";
}

void PlaceMarks::flush_save(Session &session, OpenResult &opened)
{
    if (unsaved_)
        save_now(session, opened);
}

void PlaceMarks::save_now(Session &session, OpenResult &opened)
{
    save_error_ = opened.save_place_notes(place_notes_of(session), session.result_number);
    unsaved_ = !save_error_.empty() && !opened.place_notes_refused();
    if (save_error_.empty())
        write_report(session, opened);
}

void PlaceMarks::write_report(const Session &session, OpenResult &opened)
{
    const OpenResult::ShownResult shown = opened.shown_result();
    if (!shown.result || shown.number != session.result_number)
        return;
    reported_.emplace();
    std::vector<ReportedPlace> box;
    for (std::size_t k = 0; k < session.places.size(); k++)
    {
        const ScenePlace &p = session.places[k];
        ReportedPlace &place = box.emplace_back();
        if (p.spot)
            place.seen = seen_.of(session, p);
        if (place.seen.complete)
            reported_->insert(p.id);
        place.said = card(session, shown.result, shown.number, k);
        if (const CardLine found = found_at_mark(session, k, place.said); !found.text.empty())
            place.said.insert(place.said.begin(), found);
    }
    opened.save_places_report(places_report(session, *shown.result, box), has_marks(session), shown.number);
}

void PlaceMarks::follow_report(const Session &session, OpenResult &opened)
{
    if (reported_ && std::any_of(session.places.begin(), session.places.end(), [&](const ScenePlace &p) { return p.spot && !reported_->contains(p.id) && seen_.of(session, p).complete; }))
        write_report(session, opened);
}

void PlaceMarks::go_to(std::size_t k, Session &session, OpenResult &opened)
{
    selected_ = k;
    // one given up or never given a number loads again (master review of 606386d4); one that could not be loaded
    // waits for its box's "Try again"
    for (std::uint64_t &id : session.places[k].full_density)
        if (id == 0 || !opened.section_wanted(id))
            id = 0; // asked again by ask_full_density
}
