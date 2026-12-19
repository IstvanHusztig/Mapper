#include "surface_finder.h"

#include <algorithm>
#include <chrono>
#include <exception>
#include <utility>

namespace
{
    std::size_t one_in(std::size_t points) { return std::max<std::size_t>(1, (points + SurfaceFinder::most_points - 1) / SurfaceFinder::most_points); }
}

void look_up(const CloudSurfaces &surfaces, const std::vector<CloudPoint> &points, SurfaceLookup &lookup, std::size_t &budget, ParallelExecutor &parallel)
{
    constexpr std::size_t block = 16384;
    const std::size_t from = lookup.done, to = std::min(points.size(), from + budget);
    lookup.found.resize(points.size());
    parallel.for_each_index((to - from + block - 1) / block, [&](std::size_t b) {
        for (std::size_t k = from + b * block; k < std::min(to, from + (b + 1) * block); k++)
            lookup.found[k] = surfaces.of(points[k].position);
    });
    budget -= to - from;
    lookup.done = to;
}

DiscUpload::Step DiscUpload::advance(const FoundSurfaces &found, const std::vector<CloudPoint> &points, std::size_t &budget, ParallelExecutor &parallel)
{
    if (on_card_ == found.number)
        return Step::Nothing;
    if (found.number == 0 || !found.surfaces || points.empty())
    {
        *this = DiscUpload();
        on_card_ = found.number;
        return Step::Clear;
    }
    if (looked_up_from_ != found.number)
    {
        lookup_ = SurfaceLookup();
        looked_up_from_ = found.number;
    }
    look_up(*found.surfaces, points, lookup_, budget, parallel);
    if (!lookup_.complete(points))
        return Step::Later;
    on_card_ = found.number;
    return Step::Upload;
}

SurfaceFinder::SurfaceFinder(ParallelExecutor &parallel, Logger &logger, std::function<void()> found) : parallel_(parallel), logger_(logger), found_(std::move(found)) {}

SurfaceFinder::~SurfaceFinder()
{
    drop_job();
    wait();
}

void SurfaceFinder::drop_job()
{
    if (!job_)
        return;
    job_->dropped = true;
    job_->stop->store(true);
}

void SurfaceFinder::wait()
{
    if (job_ && job_->thread.joinable())
        job_->thread.join();
}

FoundSurfaces SurfaceFinder::of(const DiscCloud &cloud) const
{
    const auto known = known_.find(cloud);
    return known == known_.end() ? FoundSurfaces() : known->second.found;
}

void SurfaceFinder::take_answer()
{
    if (!job_)
        return;
    std::optional<Answer> answer;
    {
        const std::lock_guard lock(mutex_);
        answer.swap(answer_);
    }
    if (!answer)
        return;
    wait();
    if (!job_->dropped)
    {
        Known &known = known_[job_->cloud];
        known.content = job_->content;
        known.found = answer->surfaces ? FoundSurfaces{answer->surfaces, ++next_number_} : FoundSurfaces();
        if (answer->surfaces)
        {
            const CloudSurfaces::Counts finest = answer->surfaces->counts()[0];
            log_info(logger_) << "result view: the surfaces for the discs found in " << answer->seconds << " s from " << answer->points << " points"
                              << (answer->each_stands_for > 1 ? " (one in " + std::to_string(answer->each_stands_for) + ")" : std::string()) << ": " << finest.surface
                              << " of " << finest.cells << " cells of 5 cm on a surface, " << answer->surfaces->bytes() / 1'000'000 << " MB kept";
        }
        else
            log_error(logger_) << "result view: the surfaces for the discs could not be found (" << answer->failure << "); those points stay points";
    }
    job_.reset();
}

void SurfaceFinder::start(const DiscCloud &cloud, std::uint64_t content, std::vector<Eigen::Vector3f> positions, std::size_t each_stands_for)
{
    job_.emplace();
    job_->cloud = cloud;
    job_->content = content;
    job_->thread = std::thread([this, positions = std::move(positions), each_stands_for, stop = job_->stop]() mutable {
        Answer answer;
        answer.points = positions.size();
        answer.each_stands_for = each_stands_for;
        const auto t0 = std::chrono::steady_clock::now();
        try
        {
            auto surfaces = std::make_shared<CloudSurfaces>(CloudSurfaceRule(), static_cast<double>(each_stands_for));
            constexpr std::size_t step = 65536; // points between two looks at whether it is still wanted
            for (std::size_t k = 0; k < positions.size() && !(k % step == 0 && stop->load()); k++)
                surfaces->add(positions[k]);
            if (!stop->load())
            {
                surfaces->judge(parallel_);
                answer.surfaces = std::move(surfaces);
            }
            else
                answer.failure = "not wanted any more";
        }
        catch (const std::exception &e)
        {
            answer.failure = e.what();
        }
        answer.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        {
            const std::lock_guard lock(mutex_);
            answer_ = std::move(answer);
        }
        found_();
    });
}

SurfaceFinder::Wanted SurfaceFinder::wanted_clouds(const Scene &scene, bool wanted)
{
    Wanted clouds;
    std::map<std::size_t, std::uint64_t> seen;
    settling_ = false;
    for (std::size_t n = 0; wanted && n < scene.sessions.size(); n++)
    {
        const Session &session = scene.sessions[n];
        if (!session.shown || session.result_number == 0)
            continue;
        seen[n] = session.cloud_content();
        // a cloud still filled is left until it stands for a frame
        const auto before = seen_.find(n);
        const bool stands = before != seen_.end() && before->second == session.cloud_content();
        if (session.points() > 0 && stands)
            clouds[{n, 0}] = session.cloud_content();
        settling_ = settling_ || (session.points() > 0 && !stands);
        for (const SectionCloud &section : session.sections())
            if (section.shown && !section.points.empty())
                clouds[{n, section.id}] = section.id;
    }
    seen_.swap(seen);
    return clouds;
}

void SurfaceFinder::update(const Scene &scene, bool wanted)
{
    take_answer();
    const Wanted clouds = wanted_clouds(scene, wanted);
    const auto still_wanted = [&](const DiscCloud &cloud, std::uint64_t content) {
        const auto found = clouds.find(cloud);
        return found != clouds.end() && found->second == content;
    };
    std::erase_if(known_, [&](const auto &known) { return !still_wanted(known.first, known.second.content); });
    if (job_ && !still_wanted(job_->cloud, job_->content))
        drop_job();
    start_next(scene, clouds);
}

void SurfaceFinder::start_next(const Scene &scene, const Wanted &clouds)
{
    waiting_ = false;
    for (const auto &[cloud, content] : clouds)
    {
        if (known_.contains(cloud) || (job_ && !job_->dropped && job_->cloud == cloud))
            continue;
        if (job_)
        {
            waiting_ = true; // one at a time
            return;
        }
        const Session &session = scene.sessions[cloud.session];
        std::vector<Eigen::Vector3f> positions;
        std::size_t n = 1;
        if (cloud.section == 0)
        {
            n = one_in(session.points());
            positions = session.cloud_positions(n);
        }
        else
        {
            const auto section = std::find_if(session.sections().begin(), session.sections().end(), [&](const SectionCloud &s) { return s.id == cloud.section; });
            n = one_in(section->points.size());
            positions = positions_of(section->points, n);
        }
        start(cloud, content, std::move(positions), n);
    }
}
