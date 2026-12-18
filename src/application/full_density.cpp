#include "full_density.h"

#include <limits>

#include <algorithm>

std::vector<std::size_t> chunks_covering(const std::vector<ChunkTimes> &chunks, double from_s, double to_s)
{
    std::vector<std::size_t> out;
    for (std::size_t c = 0; c < chunks.size(); c++)
        if (chunks[c].last_s >= from_s && chunks[c].first_s <= to_s)
            out.push_back(c);
    return out;
}

std::vector<SavedPoint> section_points(const std::vector<SavedPoint> &points, double from_s, double to_s, std::size_t limit,
                                       const std::optional<SectionBall> &ball)
{
    std::vector<SavedPoint> inside;
    for (const SavedPoint &p : points)
        if (p.time_s >= from_s && p.time_s <= to_s && (!ball || ball->holds(p.position)))
            inside.push_back(p);
    std::stable_sort(inside.begin(), inside.end(), [](const SavedPoint &a, const SavedPoint &b) { return a.time_s < b.time_s; });
    if (inside.size() <= limit)
        return inside;
    if (limit == 0)
        return {};
    // every k-th point, k the smallest step that keeps it within the limit
    const std::size_t step = (inside.size() + limit - 1) / limit;
    std::vector<SavedPoint> thinned;
    thinned.reserve(inside.size() / step + 1);
    for (std::size_t i = 0; i < inside.size(); i += step)
        thinned.push_back(inside[i]);
    return thinned;
}

SectionFit section_fit(std::size_t loaded, std::size_t added, std::size_t limit, std::size_t room, bool consent)
{
    const std::size_t total = loaded + added;
    if (total <= limit)
        return SectionFit::Fits;
    if (total > std::max(limit, room))
        return SectionFit::NoRoom;
    return consent ? SectionFit::Fits : SectionFit::NeedsConsent;
}

void LoadedSections::add(std::uint64_t section, std::size_t points)
{
    if (holds(section))
        return;
    entries_.push_back({section, points});
    points_ += points;
}

std::optional<std::size_t> LoadedSections::points_of(std::uint64_t section) const
{
    for (const Entry &e : entries_)
        if (e.section == section)
            return e.points;
    return std::nullopt;
}

bool LoadedSections::shown(std::uint64_t section) const
{
    return std::any_of(entries_.begin(), entries_.end(), [&](const Entry &e) { return e.section == section && e.shown; });
}

bool LoadedSections::set_shown(std::uint64_t section, bool shown)
{
    for (Entry &e : entries_)
        if (e.section == section && e.shown != shown)
        {
            e.shown = shown;
            points_ = shown ? points_ + e.points : points_ - e.points;
            return true;
        }
    return false;
}

std::size_t LoadedSections::hidden() const
{
    return static_cast<std::size_t>(std::count_if(entries_.begin(), entries_.end(), [](const Entry &e) { return !e.shown; }));
}

std::size_t LoadedSections::hidden_points() const
{
    std::size_t n = 0;
    for (const Entry &e : entries_)
        n += e.shown ? 0 : e.points;
    return n;
}

bool LoadedSections::holds(std::uint64_t section) const
{
    return std::any_of(entries_.begin(), entries_.end(), [&](const Entry &e) { return e.section == section; });
}

bool FrameCapacity::measured(std::size_t points, double ms)
{
    if (points == 0 || !(ms > 0.0))
        return false;
    per_point_ms_.push_back(ms / static_cast<double>(std::max(points, least_points)));
    if (per_point_ms_.size() > frames)
        per_point_ms_.pop_front();
    if (per_point_ms_.size() < first_frames)
        return false;
    std::vector<double> sorted(per_point_ms_.begin(), per_point_ms_.end());
    std::sort(sorted.begin(), sorted.end());
    const double slow = sorted[(sorted.size() - 1) * 9 / 10];
    const auto estimate = static_cast<std::size_t>(frame_ms / slow);
    if (points_ && std::abs(static_cast<double>(estimate) - static_cast<double>(*points_)) <= 0.25 * static_cast<double>(*points_))
        return false;
    points_ = estimate;
    return true;
}

int overview_level(const std::array<std::size_t, coarser_grid_levels + 1> &shown_at, std::size_t section_points, std::optional<std::size_t> within)
{
    if (!within)
        return 0;
    for (int l = 0; l <= coarser_grid_levels; l++)
        if (shown_at[static_cast<std::size_t>(l)] + section_points <= *within)
            return l;
    return coarser_grid_levels;
}

std::size_t section_limit(const std::array<std::size_t, coarser_grid_levels + 1> &shown_at, std::size_t within)
{
    const std::size_t drawn = shown_at[static_cast<std::size_t>(overview_level(shown_at, 0, within))];
    return within > drawn ? within - drawn : 0;
}

std::size_t section_room(const std::array<std::size_t, coarser_grid_levels + 1> &shown_at, std::size_t within)
{
    const std::size_t coarsest = shown_at[static_cast<std::size_t>(coarser_grid_levels)];
    return within > coarsest ? within - coarsest : 0;
}

bool LoadedSections::remove(std::uint64_t section)
{
    const auto at = std::find_if(entries_.begin(), entries_.end(), [&](const Entry &e) { return e.section == section; });
    if (at == entries_.end())
        return false;
    if (at->shown)
        points_ -= at->points;
    entries_.erase(at);
    return true;
}

void SectionBook::belong_to(std::uint64_t result)
{
    if (result == result_)
        return;
    result_ = result;
    hide_on_load_.clear();
    requests_.clear();
    waiting_.clear();
    loaded_ = LoadedSections();
    consent_ = false;
    read_error_.clear();
    reading_given_up_ = reading_ != 0; // its read ends for a result no longer shown
}

bool SectionBook::set_budget(std::size_t limit, float spot_radius_m)
{
    if (budget_set_ && limit == limit_ && spot_radius_m == radius_m_)
        return false;
    const bool radius_changed = spot_radius_m != radius_m_;
    budget_set_ = true;
    limit_ = limit;
    radius_m_ = spot_radius_m;
    return read_waiting_again(radius_changed);
}

bool SectionBook::read_waiting_again(bool radius_changed)
{
    // read again only what the new values can change (master review of 12e81a05: the limit moves with every section
    // loaded): a spot's points when its ball changed; the others are judged by their counts, read again only once they
    // fit (a section thinned when it was read has at least its count: it is read again, with the limit of now, once
    // even that fits)
    for (auto it = waiting_.begin(); it != waiting_.end();)
        if (radius_changed && it->ask.spot)
        {
            requests_.push_back(it->ask);
            it = waiting_.erase(it);
        }
        else
            ++it;
    return judge_waiting();
}

bool SectionBook::set_room(std::size_t room)
{
    if (room_ && *room_ == room)
        return false;
    room_ = room;
    return read_waiting_again(false);
}

std::size_t SectionBook::read_limit() const
{
    return limit_ > 0 ? limit_ : room();
}

std::size_t SectionBook::room() const
{
    return room_ ? *room_ : std::numeric_limits<std::size_t>::max();
}

std::uint64_t SectionBook::ask(std::uint64_t result, double from_s, double to_s, const std::optional<Eigen::Vector3f> &spot)
{
    if (result == 0 || result != result_)
        return 0;
    requests_.push_back({++next_id_, std::min(from_s, to_s), std::max(from_s, to_s), spot});
    return next_id_;
}

std::optional<SectionRead> SectionBook::next()
{
    if (!has_requests())
        return std::nullopt;
    const Ask a = requests_.front();
    requests_.erase(requests_.begin());
    reading_ = a.id;
    being_read_ = a;
    reading_given_up_ = false;
    SectionRead read{a.id, result_, a.from_s, a.to_s, read_limit(), std::nullopt};
    if (a.spot)
        read.ball = SectionBall{*a.spot, radius_m_};
    return read;
}

SectionFiled SectionBook::file(const SectionRead &read, std::size_t points, const std::string &error)
{
    const bool given_up = reading_given_up_ || reading_ != read.id;
    const std::optional<Ask> ask = being_read_;
    reading_ = 0;
    being_read_.reset();
    reading_given_up_ = false;
    if (read.result != result_)
        return SectionFiled::OtherResult;
    if (given_up || !ask)
        return SectionFiled::GivenUp;
    if (!error.empty())
    {
        read_error_ = error;
        return SectionFiled::Failed;
    }
    read_error_.clear();
    // hidden before it came: loaded hidden, not judged (not drawn, not counted)
    if (std::find(hide_on_load_.begin(), hide_on_load_.end(), read.id) != hide_on_load_.end())
    {
        std::erase(hide_on_load_, read.id);
        loaded_.add(read.id, points);
        loaded_.set_shown(read.id, false);
        return SectionFiled::Loaded;
    }
    // read with nothing to keep (the overview at its coarsest fills the frame, master review of 12e81a05): its points
    // are not known, never loaded empty (it would hide the overview there); it waits for room, counted as one point
    if (read.limit == 0)
    {
        waiting_.push_back({*ask, 1});
        return SectionFiled::NoRoom;
    }
    const SectionFit fit = section_fit(loaded_.points(), points, limit_, room(), consent_);
    if (fit == SectionFit::Fits)
    {
        loaded_.add(read.id, points);
        return SectionFiled::Loaded;
    }
    waiting_.push_back({*ask, points});
    return fit == SectionFit::NoRoom ? SectionFiled::NoRoom : SectionFiled::Waits;
}

bool SectionBook::drop(std::uint64_t section)
{
    std::erase(hide_on_load_, section);
    const auto asked = std::find_if(requests_.begin(), requests_.end(), [&](const Ask &a) { return a.id == section; });
    if (asked != requests_.end())
    {
        requests_.erase(asked);
        return false;
    }
    const auto waiting = std::find_if(waiting_.begin(), waiting_.end(), [&](const Waiting &w) { return w.ask.id == section; });
    if (waiting != waiting_.end())
    {
        waiting_.erase(waiting);
        return false;
    }
    if (reading_ == section)
    {
        reading_given_up_ = true;
        return false;
    }
    if (!loaded_.remove(section))
        return false;
    if (loaded_.points() <= limit_)
        consent_ = false; // back within the limit: the next one over it asks again
    judge_waiting();
    return true;
}

SectionFit SectionBook::show(std::uint64_t section)
{
    std::erase(hide_on_load_, section);
    const std::optional<std::size_t> points = loaded_.points_of(section);
    if (!points || loaded_.shown(section))
        return SectionFit::Fits;
    const SectionFit fit = section_fit(loaded_.points(), *points, limit_, room(), consent_);
    if (fit == SectionFit::Fits)
        loaded_.set_shown(section, true);
    return fit;
}

bool SectionBook::hide(std::uint64_t section)
{
    if (!loaded_.holds(section))
    {
        if (!wanted(section) || std::find(hide_on_load_.begin(), hide_on_load_.end(), section) != hide_on_load_.end())
            return false;
        hide_on_load_.push_back(section);
        // one waiting over the limit no longer waits for the user's consent: read again, it joins hidden
        const auto waiting = std::find_if(waiting_.begin(), waiting_.end(), [&](const Waiting &w) { return w.ask.id == section; });
        if (waiting == waiting_.end())
            return false;
        requests_.push_back(waiting->ask);
        waiting_.erase(waiting);
        return has_requests();
    }
    if (!loaded_.set_shown(section, false))
        return false;
    if (loaded_.points() <= limit_)
        consent_ = false; // back within the limit: the next one over it asks again
    return judge_waiting();
}

SectionStatus SectionBook::status(std::uint64_t section) const
{
    if (section == 0)
        return SectionStatus::None;
    if (loaded_.holds(section))
        return loaded_.shown(section) ? SectionStatus::Shown : SectionStatus::Hidden;
    if (section == reading_)
        return reading_given_up_ ? SectionStatus::None : SectionStatus::Reading;
    if (std::any_of(requests_.begin(), requests_.end(), [&](const Ask &a) { return a.id == section; }))
        return SectionStatus::Asked;
    for (const Waiting &w : waiting_)
        if (w.ask.id == section)
            return section_fit(loaded_.points(), w.points, limit_, room(), true) == SectionFit::NoRoom ? SectionStatus::NoRoom
                                                                                                    : SectionStatus::Waiting;
    return SectionStatus::None;
}

bool SectionBook::consent()
{
    consent_ = true;
    return judge_waiting();
}

bool SectionBook::judge_waiting()
{
    std::size_t planned = loaded_.points();
    for (auto it = waiting_.begin(); it != waiting_.end();)
        if (section_fit(planned, it->points, limit_, room(), consent_) == SectionFit::Fits)
        {
            planned += it->points;
            requests_.push_back(it->ask); // read again: a waiting section keeps no points
            it = waiting_.erase(it);
        }
        else
            ++it;
    return has_requests();
}

bool SectionBook::wanted(std::uint64_t section) const
{
    if (section == 0)
        return false;
    if (section == reading_)
        return !reading_given_up_;
    return std::any_of(requests_.begin(), requests_.end(), [&](const Ask &a) { return a.id == section; }) ||
           std::any_of(waiting_.begin(), waiting_.end(), [&](const Waiting &w) { return w.ask.id == section; }) || loaded_.holds(section);
}

FullDensityState SectionBook::state() const
{
    FullDensityState s;
    s.loaded_points = loaded_.points();
    s.limit = limit_;
    s.measured = budget_set_;
    s.over_limit = consent_;
    s.read_error = read_error_;
    s.hidden = loaded_.hidden();
    s.hidden_points = loaded_.hidden_points();
    // judged as if the user had agreed: what would still not fit has no room; the rest waits for the consent (or, once
    // given, only until judge_waiting reads it again)
    for (const Waiting &w : waiting_)
        if (section_fit(s.loaded_points, w.points, limit_, room(), true) == SectionFit::NoRoom)
            s.no_room++;
        else
        {
            s.waiting++;
            s.waiting_points += w.points;
        }
    return s;
}
