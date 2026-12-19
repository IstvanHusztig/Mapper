#include "web_finder.h"

#include "point_web.h"

#include <algorithm>
#include <chrono>

namespace
{
    const SectionCloud *section_of(const Session &session, std::uint64_t id)
    {
        const auto found = std::find_if(session.sections().begin(), session.sections().end(), [&](const SectionCloud &s) { return s.id == id; });
        return found == session.sections().end() ? nullptr : &*found;
    }

    std::vector<CloudPoint> points_of(const Session &session, const DiscCloud &cloud)
    {
        if (cloud.section == 0)
            return session.cloud_points();
        const SectionCloud *section = section_of(session, cloud.section);
        return section ? section->points : std::vector<CloudPoint>();
    }
}

std::shared_ptr<const FoundWeb> make_web(const std::vector<CloudPoint> &points, double grid_m, double cell_m, std::size_t most_points, ParallelExecutor &parallel,
                                         const std::atomic<bool> &stop)
{
    auto web = std::make_shared<FoundWeb>();
    const auto thin = [&](const std::vector<CloudPoint> &from) {
        std::vector<CloudPoint> kept;
        const std::vector<std::uint32_t> order = web_point_order(positions_of(from), grid_m, cell_m);
        kept.reserve(order.size());
        for (const std::uint32_t k : order)
            kept.push_back(from[k]);
        return kept;
    };
    web->points = thin(points);
    while (web->points.size() > most_points && !stop.load())
    {
        cell_m = 1.25 * (cell_m > 0.0 ? cell_m : grid_m);
        grid_m = std::max(grid_m, cell_m);
        web->points = thin(web->points);
    }
    web->grid_m = grid_m;
    const std::vector<Eigen::Vector3f> positions = positions_of(web->points);
    web->lines = gabriel_web(positions, grid_m, parallel, [&] { return stop.load(); });
    web->lengths = web_line_lengths(positions, web->lines, grid_m);
    return web;
}

std::vector<WebBlock> web_blocks(const FoundWeb &web, const std::vector<std::uint32_t> &lines)
{
    constexpr std::size_t block_lines = 8192;
    std::vector<WebBlock> blocks;
    for (std::size_t first = 0; first < lines.size() / 2; first += block_lines)
    {
        WebBlock block{static_cast<std::uint32_t>(first), static_cast<std::uint32_t>(std::min(block_lines, lines.size() / 2 - first)), {}};
        for (std::size_t k = 2 * first; k < 2 * (first + block.lines); k++)
            block.box.extend(web.points[lines[k]].position);
        blocks.push_back(block);
    }
    return blocks;
}

std::vector<std::pair<std::uint32_t, std::uint32_t>> web_runs(const std::vector<WebBlock> &blocks, const CubeView &view, double grid_m)
{
    std::vector<std::pair<std::uint32_t, std::uint32_t>> runs;
    for (const WebBlock &block : blocks)
    {
        if (!view.sees(block.box) || view.spacing_m(block.box) > grid_m)
            continue;
        if (!runs.empty() && runs.back().first + runs.back().second == block.first)
            runs.back().second += block.lines;
        else
            runs.emplace_back(block.first, block.lines);
    }
    return runs;
}

WebChoice web_choice(const Session &session, const DiscCloud &cloud, float reach)
{
    WebChoice choice{reach, {}};
    for (const SectionCloud &section : session.sections())
        if (cloud.section == 0 && section.shown)
            choice.covering.push_back(section.id);
    return choice;
}

std::vector<std::uint32_t> web_lines_shown(const FoundWeb &web, const Session &session, const WebChoice &choice)
{
    std::vector<std::uint32_t> lines = web_lines_up_to(web.lines, web.lengths, choice.reach);
    if (choice.covering.empty())
        return lines;
    std::vector<char> covered(web.points.size(), 0);
    for (const std::uint64_t id : choice.covering)
        if (const SectionCloud *section = section_of(session, id))
            for (std::size_t k = 0; k < covered.size(); k++)
                covered[k] = covered[k] || section->covers(web.points[k]);
    std::size_t kept = 0;
    for (std::size_t k = 0; k < lines.size(); k += 2)
        if (!covered[lines[k]] && !covered[lines[k + 1]])
        {
            lines[kept++] = lines[k];
            lines[kept++] = lines[k + 1];
        }
    lines.resize(kept);
    return lines;
}

bool web_drawn(const Scene &scene, const DiscCloud &cloud, bool cloud_shown)
{
    if (cloud.session >= scene.sessions.size() || !scene.sessions[cloud.session].shown)
        return false;
    if (cloud.section == 0)
        return cloud_shown;
    const SectionCloud *section = section_of(scene.sessions[cloud.session], cloud.section);
    return section && section->shown;
}

WebFinder::WebFinder(ParallelExecutor &parallel, Logger &logger, std::function<void()> found) : parallel_(parallel), logger_(logger), found_(std::move(found)) {}

WebFinder::~WebFinder()
{
    if (job_)
        job_->stop->store(true);
    wait();
}

void WebFinder::wait()
{
    if (job_ && job_->thread.joinable())
        job_->thread.join();
}

std::shared_ptr<const FoundWeb> WebFinder::of(const DiscCloud &cloud) const
{
    const auto known = known_.find(cloud);
    return known == known_.end() ? nullptr : known->second.web;
}

std::vector<DiscCloud> WebFinder::found() const
{
    std::vector<DiscCloud> clouds;
    for (const auto &[cloud, known] : known_)
        if (known.web)
            clouds.push_back(cloud);
    return clouds;
}

// The saved results' clouds and their sections. A cloud is started once it stands for a frame (it may still be
// filled), a hidden section not before it is shown; a web already found stays while either is there.
WebFinder::Targets WebFinder::targets_of(const Scene &scene, bool wanted, double grid_m)
{
    Targets targets;
    std::map<std::size_t, std::uint64_t> seen;
    settling_ = false;
    for (std::size_t n = 0; wanted && n < scene.sessions.size(); n++)
    {
        const Session &session = scene.sessions[n];
        if (!session.shown || session.result_number == 0 || session.points() == 0)
            continue;
        const std::uint64_t content = session.cloud_content();
        const auto before = seen_.find(n);
        const bool stands = before != seen_.end() && before->second == content;
        seen[n] = content;
        settling_ = settling_ || !stands;
        targets[{n, 0}] = Target{{content, grid_m}, stands};
        for (const SectionCloud &section : session.sections())
            targets[{n, section.id}] = Target{{section.id, grid_m}, section.shown && !section.points.empty()};
    }
    seen_.swap(seen);
    return targets;
}

void WebFinder::take_answer()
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
    if (!job_->stop->load())
    {
        const std::string whose = job_->cloud.section == 0 ? "the cloud" : "section " + std::to_string(job_->cloud.section);
        known_[job_->cloud] = Known{job_->source, answer->web};
        if (answer->web)
            log_info(logger_) << "result view: the web of " << whose << " found in " << answer->seconds << " s: " << answer->web->lengths.size() << " lines between "
                              << answer->web->points.size() << " points, grid " << 100.0 * answer->web->grid_m << " cm";
        else
            log_error(logger_) << "result view: the web of " << whose << " could not be found (" << answer->failure << ")";
    }
    job_.reset();
}

void WebFinder::update(const Scene &scene, bool wanted, double grid_m)
{
    take_answer();
    const bool dense = grid_m < least_grid_m;
    if (dense)
        grid_m = dense_grid_m;
    const Targets targets = targets_of(scene, wanted, grid_m);
    const auto there = [&](const DiscCloud &cloud, const Source &source) {
        const auto target = targets.find(cloud);
        return target != targets.end() && target->second.source == source;
    };
    std::erase_if(known_, [&](const auto &known) { return !there(known.first, known.second.source); });
    if (job_ && !there(job_->cloud, job_->source))
        job_->stop->store(true); // its answer is thrown away
    for (const auto &[cloud, target] : targets)
    {
        if (job_)
            return; // one at a time
        if (!target.start || known_.contains(cloud))
            continue;
        start(cloud, target.source, points_of(scene.sessions[cloud.session], cloud), cloud.section != 0 ? section_cell_m : dense ? dense_grid_m : 0.0);
    }
}

void WebFinder::start(const DiscCloud &cloud, const Source &source, std::vector<CloudPoint> points, double cell_m)
{
    job_.emplace();
    job_->cloud = cloud;
    job_->source = source;
    job_->thread = std::thread([this, points = std::move(points), grid_m = source.grid_m, cell_m, stop = job_->stop] {
        Answer answer;
        const auto t0 = std::chrono::steady_clock::now();
        try
        {
            answer.web = make_web(points, grid_m, cell_m, most_points, parallel_, *stop);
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
