#include "full_density.h"

#include <algorithm>

std::vector<std::size_t> chunks_covering(const std::vector<ChunkTimes> &chunks, double from_s, double to_s)
{
    std::vector<std::size_t> out;
    for (std::size_t c = 0; c < chunks.size(); c++)
        if (chunks[c].last_s >= from_s && chunks[c].first_s <= to_s)
            out.push_back(c);
    return out;
}

std::vector<SavedPoint> section_points(const std::vector<SavedPoint> &points, double from_s, double to_s,
                                       const std::optional<SectionBall> &ball)
{
    std::vector<SavedPoint> inside;
    for (const SavedPoint &p : points)
        if (p.time_s >= from_s && p.time_s <= to_s && (!ball || ball->holds(p.position)))
            inside.push_back(p);
    std::stable_sort(inside.begin(), inside.end(), [](const SavedPoint &a, const SavedPoint &b) { return a.time_s < b.time_s; });
    return inside;
}

void LoadedSections::add(std::uint64_t section, std::size_t points)
{
    if (holds(section))
        return;
    entries_.push_back({section, points});
    points_ += points;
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
    not_loaded_.clear();
    loaded_ = LoadedSections();
    reading_given_up_ = reading_ != 0; // its read ends for a result no longer shown
}

std::uint64_t SectionBook::ask(std::uint64_t result, double from_s, double to_s, const std::optional<Eigen::Vector3f> &spot)
{
    if (result == 0 || result != result_)
        return 0;
    requests_.push_back({++next_id_, std::min(from_s, to_s), std::max(from_s, to_s), spot});
    return next_id_;
}

std::optional<SectionRead> SectionBook::next(std::size_t most_points)
{
    if (requests_.empty())
        return std::nullopt;
    const Ask a = requests_.front();
    requests_.erase(requests_.begin());
    reading_ = a.id;
    reading_given_up_ = false;
    SectionRead read{a.id, result_, a.from_s, a.to_s, most_points, std::nullopt};
    if (a.spot)
        read.ball = SectionBall{*a.spot, radius_m_};
    return read;
}

SectionFiled SectionBook::file(const SectionRead &read, std::size_t points, const std::string &error)
{
    const bool given_up = reading_given_up_ || reading_ != read.id;
    reading_ = 0;
    reading_given_up_ = false;
    if (read.result != result_)
        return SectionFiled::OtherResult;
    if (given_up)
        return SectionFiled::GivenUp;
    if (!error.empty())
    {
        not_loaded_.push_back({read.id, SectionStatus::Failed});
        return SectionFiled::Failed;
    }
    if (points > read.most_points)
    {
        not_loaded_.push_back({read.id, SectionStatus::NoMemory});
        return SectionFiled::NoMemory;
    }
    loaded_.add(read.id, points);
    if (std::erase(hide_on_load_, read.id) > 0)
        loaded_.set_shown(read.id, false);
    return SectionFiled::Loaded;
}

void SectionBook::put_back(const SectionRead &read)
{
    const bool still_wanted = !reading_given_up_ && reading_ == read.id && read.result == result_;
    reading_ = 0;
    reading_given_up_ = false;
    if (still_wanted)
        requests_.insert(requests_.begin(), {read.id, read.from_s, read.to_s, read.ball ? std::optional<Eigen::Vector3f>(read.ball->centre) : std::nullopt});
}

bool SectionBook::drop(std::uint64_t section)
{
    std::erase(hide_on_load_, section);
    std::erase_if(requests_, [&](const Ask &a) { return a.id == section; });
    std::erase_if(not_loaded_, [&](const NotLoaded &n) { return n.id == section; });
    if (section != 0 && reading_ == section)
        reading_given_up_ = true;
    return loaded_.remove(section);
}

void SectionBook::set_shown(std::uint64_t section, bool shown)
{
    std::erase(hide_on_load_, section);
    if (!loaded_.set_shown(section, shown) && !loaded_.holds(section) && !shown && wanted(section))
        hide_on_load_.push_back(section);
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
    const auto tried = std::find_if(not_loaded_.begin(), not_loaded_.end(), [&](const NotLoaded &n) { return n.id == section; });
    return tried == not_loaded_.end() ? SectionStatus::None : tried->why;
}

bool SectionBook::wanted(std::uint64_t section) const
{
    return status(section) != SectionStatus::None;
}

FullDensityState SectionBook::state() const
{
    FullDensityState s;
    s.loaded_points = loaded_.points();
    s.hidden = loaded_.hidden();
    s.hidden_points = loaded_.hidden_points();
    s.reading = reading();
    return s;
}
