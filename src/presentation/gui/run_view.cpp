#include "run_view.h"

#include "gui_view_model.h"

#include "result_places.h"
#include "session_places.h"

#include <lidar_odometry.h>
#include <loop_closure.h>

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

namespace
{
    std::uint64_t preview_voxel_key(const Eigen::Vector3d &p, double grid_m)
    {
        // 21 bits per axis around 0: +-104 km at 0.1 m
        auto cell = [&](double v) { return static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(v / grid_m)) + (1ll << 20)) & 0x1FFFFF; };
        return (cell(p.x()) << 42) | (cell(p.y()) << 21) | cell(p.z());
    }
}

void PreviewCloud::clear(Session &session)
{
    session.clear_cloud();
    voxels_.clear();
    next_window_ = 0;
    voxel_m_ = first_voxel_m;
}

void PreviewCloud::coarsen(Session &session, Logger &logger)
{
    // until clearly under the limit, so a cloud that thins little is not thinned again a few points later (master
    // review of d9b8cb4c)
    do
    {
        voxel_m_ *= coarser_by;
        session.thin_cloud(static_cast<float>(voxel_m_));
    } while (static_cast<double>(session.points()) > 0.8 * static_cast<double>(max_points));
    voxels_.clear();
    for (const CloudChunk &chunk : session.cloud())
        for (const CloudPoint &p : chunk.points)
            voxels_.insert(preview_voxel_key(p.position.cast<double>(), voxel_m_));
    log_info(logger) << "point cloud preview: " << max_points << " points reached, now on a " << voxel_m_ << " m grid (" << session.points()
                     << " points)";
}

void PreviewCloud::add_windows(Session &session, const OdometryPipeline &run, std::size_t limit, const Eigen::Vector3d &sensor, Logger &logger)
{
    limit = std::min(limit, run.windows.size());
    for (std::size_t n = 0; n < windows_per_frame && next_window_ < limit; n++)
        add_window(session, run, next_window_++, sensor, logger);
    session.set_even_grid(voxel_m_);
}

void PreviewCloud::add_window(Session &session, const OdometryPipeline &run, std::size_t window, const Eigen::Vector3d &sensor, Logger &logger)
{
    std::vector<Point3Di> points;
    if (!run.load_window_points(window, points))
        return;
    const auto &trajectory = run.windows[window].poses;
    const double start = run.windows.front().timestamps.empty() ? 0.0 : run.windows.front().timestamps.front().first;
    for (const auto &p : points)
    {
        if (p.index_pose < 0 || p.index_pose >= static_cast<int>(trajectory.size()))
            continue;
        const Eigen::Vector3d g = trajectory[p.index_pose] * p.point;
        if (session.points() >= max_points)
            coarsen(session, logger);
        if (!voxels_.insert(preview_voxel_key(g, voxel_m_)).second)
            continue;
        session.add_point({g.cast<float>(), p.intensity, static_cast<float>(p.timestamp - start), static_cast<float>((p.point - sensor).norm())});
    }
}

void TrajectoryCopy::clear(Session &session)
{
    session.clear_nodes();
    next_window_ = 0;
}

void TrajectoryCopy::add_windows(Session &session, const OdometryPipeline &run, std::size_t limit)
{
    limit = std::min(limit, run.windows.size());
    const auto time = [&](std::size_t window, std::size_t node) {
        const auto &timestamps = run.windows[window].timestamps;
        return node < timestamps.size() ? timestamps[node].first : 0.0;
    };
    for (; next_window_ < limit; next_window_++)
    {
        const std::vector<Eigen::Affine3d> &poses = run.windows[next_window_].poses;
        for (std::size_t n = 0; n < poses.size(); n++)
            session.add_node({poses[n].translation().cast<float>(), next_window_, static_cast<float>(time(next_window_, n) - time(0, 0))});
    }
}

std::vector<SessionWindow> found_windows(const std::vector<Window> &windows, const std::vector<WindowVerdict> &verdicts, const LoopOdometryRule &rule)
{
    std::vector<SessionWindow> found(windows.size());
    for (std::size_t k = 0; k < windows.size(); k++)
        if (const auto &readings = windows[k].readings)
            found[k].lidar = lidar_hold(*readings, rule);
    for (const WindowVerdict &verdict : verdicts)
        if (verdict.evidence.window >= 1 && static_cast<std::size_t>(verdict.evidence.window) <= found.size())
            found[static_cast<std::size_t>(verdict.evidence.window) - 1].verdict = verdict;
    return found;
}

void show_saved_result(Session &session, const SavedResult &result)
{
    session.name = result.name;
    session.clear_cloud();
    session.clear_nodes();
    const double start = result.trajectory.empty() ? 0.0 : result.trajectory.front().time_s;
    for (std::size_t i = 0; i < result.cloud.size(); i++)
    {
        const SavedPoint &p = result.cloud[i];
        session.add_point({p.position, static_cast<float>(p.reflectivity), static_cast<float>(p.time_s - start), 0.0f,
                           i < result.cloud_levels.size() ? result.cloud_levels[i] : std::uint8_t{255}, p.normalized});
    }
    session.normalized_reflectivity = result.normalized_reflectivity;
    if (result.cloud_finest_m > 0.0)
        session.cloud_finest_m = result.cloud_finest_m;
    const std::vector<std::size_t> of = windows_of_nodes(result.trajectory, result.windows);
    for (std::size_t n = 0; n < result.trajectory.size(); n++)
        session.add_node({result.trajectory[n].pose.translation().cast<float>(), of[n], static_cast<float>(result.trajectory[n].time_s - start)});
    const LoopOdometryRule rule = loop_odometry_rule(result.settings);
    session.windows.assign(result.windows.size(), SessionWindow());
    for (std::size_t k = 0; k < result.windows.size(); k++)
    {
        const SavedWindow &w = result.windows[k];
        session.windows[k].verdict = w.verdict;
        if (w.readings)
            session.windows[k].lidar = lidar_hold(*w.readings, rule);
    }
    // the places to check (per-term-probes 10.3), located on their nodes; the list as the user left it when the result
    // holds one (10.3b), else the found places
    session.start_s = start;
    session.window_numbers.clear();
    for (const SavedWindow &w : result.windows)
        session.window_numbers.push_back(w.window);
    const ResultPlaces found = places_of(result);
    session.places_note = found.note;
    session.found_places = scene_places(session, place_notes_from_found(found));
    session.places_not_here.places.clear();
    session.places = result.place_notes ? scene_places(session, *result.place_notes, &session.places_not_here) : session.found_places;
    session.places_file_problem = result.place_notes_note;
}

RunView::RunView()
{
    scene_.sessions.resize(2);
    runs_[0].session = run_index;
    results_[0].session = result_index;
    show(run_index);
}

std::size_t RunView::take_session()
{
    if (free_sessions_.empty())
    {
        scene_.sessions.emplace_back();
        scene_.sessions.back().shown = false;
        return scene_.sessions.size() - 1;
    }
    const std::size_t session = free_sessions_.back();
    free_sessions_.pop_back();
    return session;
}

void RunView::show_run(std::uint64_t tab)
{
    if (!runs_.contains(tab))
        runs_[tab].session = take_session();
    result_tab_ = 0;
    show(runs_.at(tab).session);
}

void RunView::show_result(std::uint64_t tab)
{
    if (!results_.contains(tab))
        results_[tab].session = take_session();
    result_tab_ = tab;
    show(results_.at(tab).session);
}

void RunView::show(std::size_t session)
{
    if (session != shown_)
        shown_before_ = std::exchange(shown_, session);
    for (std::size_t s = 0; s < scene_.sessions.size(); s++)
    {
        scene_.sessions[s].shown = s == shown_;
        scene_.sessions[s].placement = Eigen::Affine3f::Identity(); // as a merge's preview may have left them
        scene_.sessions[s].one_colour.reset();
    }
    // a node picked in another tab's session is not shown here (each tab keeps its own pick: the window's)
    if (scene_.pick && scene_.pick->session != shown_)
        scene_.pick.reset();
}

void RunView::show_merge(const std::array<std::uint64_t, 2> &tabs, const Eigen::Affine3f &second_in_first)
{
    result_tab_ = 0; // no places: they belong to one result
    const auto first = results_.find(tabs[0]), second = results_.find(tabs[1]);
    if (first == results_.end() || second == results_.end())
    {
        show(result_index); // tab 0's, empty
        return;
    }
    show(first->second.session);
    Session &kept = scene_.sessions[first->second.session], &moved = scene_.sessions[second->second.session];
    moved.shown = true;
    moved.placement = second_in_first;
    kept.one_colour = merge_colours[0];
    moved.one_colour = merge_colours[1];
}

namespace
{
    // emptied in place, not replaced: the cloud's revisions go on, so the graphics card's copies follow
    void empty_session(Session &s)
    {
        s.name.clear();
        s.clear_cloud(); // its sections with it
        s.clear_nodes();
        s.windows.clear();
        s.places.clear();
        s.found_places.clear();
        s.places_not_here.places.clear();
        s.places_note.clear();
        s.places_file_problem.clear();
        s.window_numbers.clear();
        s.result_number = 0;
    }
}

void RunView::close(std::uint64_t tab)
{
    if (tab == 0)
        return;
    // a tab whose type was changed while it was empty has a place of each kind
    const auto give_back = [this](std::size_t session) {
        empty_session(scene_.sessions[session]);
        if (scene_.pick && scene_.pick->session == session)
            scene_.pick.reset();
        free_sessions_.push_back(session);
        if (shown_ == session)
            show(run_index);
    };
    if (const auto run = runs_.find(tab); run != runs_.end())
    {
        give_back(run->second.session);
        runs_.erase(run);
    }
    if (const auto result = results_.find(tab); result != results_.end())
    {
        if (result_tab_ == tab)
            result_tab_ = 0;
        give_back(result->second.session);
        results_.erase(result);
    }
}

void RunView::run_started(std::uint64_t tab, const std::string &recording)
{
    for (auto &[other, preview] : runs_)
        preview.rebuild = false;
    const auto it = runs_.find(tab);
    if (it == runs_.end())
        return;
    RunPreview &run = it->second;
    Session &s = session_of_run(run);
    s.name = recording;
    run.cloud.clear(s);
    run.trajectory.clear(s);
    s.windows.clear();
    if (scene_.pick && scene_.pick->session == run.session)
        scene_.pick.reset();
}

bool RunView::rebuilding() const
{
    return std::any_of(runs_.begin(), runs_.end(), [](const auto &run) { return run.second.rebuild; });
}

bool RunView::update(GuiViewModel &view_model, bool run_loading)
{
    for (auto &[tab, shown] : results_)
    {
        OpenResult &opened = view_model.results().of(tab);
        take_saved_result(opened, shown);
        take_sections(opened, shown);
    }
    const std::optional<std::uint64_t> run_tab = view_model.run_tab();
    const auto run = run_tab ? runs_.find(*run_tab) : runs_.end();
    if (run_loading || run == runs_.end())
        return false;
    return view_model.running() ? add_finished_windows(view_model, run->second) : add_final_preview(view_model, run->second);
}

void RunView::run_ended(GuiViewModel &view_model, bool rebuild)
{
    const std::optional<std::uint64_t> tab = view_model.run_tab();
    const auto it = tab ? runs_.find(*tab) : runs_.end();
    if (it == runs_.end())
        return;
    const OdometryPipeline &run = view_model.run();
    Session &s = session_of_run(it->second);
    it->second.trajectory.clear(s);
    it->second.trajectory.add_windows(s, run, run.windows.size());
    // only now: the run writes the verdicts at the odometry's end
    s.windows = found_windows(run.windows, run.state.window_verdicts, loop_odometry_rule(view_model.run_config()));
    if (rebuild)
        rebuild_preview(*tab);
}

void RunView::rebuild_preview(std::uint64_t tab)
{
    drop_preview(tab);
    if (const auto run = runs_.find(tab); run != runs_.end())
        run->second.rebuild = true;
}

void RunView::drop_preview(std::uint64_t tab)
{
    const auto run = runs_.find(tab);
    if (run == runs_.end())
        return;
    run->second.cloud.clear(session_of_run(run->second));
    run->second.rebuild = false;
}

// a saved result read since the last frame: shown in its tab's session in place of what was there
void RunView::take_saved_result(OpenResult &opened, ShownResult &shown)
{
    const OpenResult::ShownResult read = opened.shown_result();
    if (!read.result || read.number == shown.number)
        return;
    shown.number = read.number;
    if (scene_.pick && scene_.pick->session == shown.session)
        scene_.pick.reset();
    Session &s = scene_.sessions[shown.session];
    show_saved_result(s, *read.result);
    s.result_number = read.number;
    shown.start_s = read.result->trajectory.empty() ? 0.0 : read.result->trajectory.front().time_s;
    log_info(opened.log()) << "result view: " << read.result->name << " shown (" << s.points() << " points, " << s.nodes().size() << " nodes)";
}

// the marked sections loaded or dropped since the last frame
void RunView::take_sections(OpenResult &opened, ShownResult &shown)
{
    if (shown.number == 0)
        return;
    Session &s = scene_.sessions[shown.session];
    const OpenResult::SectionChanges changes = opened.take_sections(shown.number);
    for (const std::uint64_t id : changes.dropped)
        s.drop_section(id);
    for (const std::shared_ptr<const OpenResult::LoadedSection> &loaded : changes.added)
    {
        SectionCloud section;
        section.id = loaded->id;
        section.from_s = static_cast<float>(loaded->from_s - shown.start_s);
        section.to_s = static_cast<float>(loaded->to_s - shown.start_s);
        section.ball = loaded->ball;
        section.no_cloud = loaded->no_cloud;
        section.shown = opened.section_status(loaded->id) != SectionStatus::Hidden; // its place hidden meanwhile (10.4d)
        section.points.reserve(loaded->points.size());
        for (const SavedPoint &p : loaded->points)
            section.points.push_back({p.position, static_cast<float>(p.reflectivity), static_cast<float>(p.time_s - shown.start_s), 0.0f, std::uint8_t{255}, p.normalized});
        section.set_cubes(loaded->cubes);
        s.add_section(std::move(section));
    }
}

// only windows the odometry has finished, and only while it runs (no stage change meanwhile); true when more wait
bool RunView::add_finished_windows(GuiViewModel &view_model, RunPreview &preview)
{
    const OdometryPipeline &run = view_model.run();
    Logger &console = view_model.log();
    const Eigen::Vector3d sensor = get_lidar_imu_lever_arm(view_model.run_config());
    Session &s = session_of_run(preview);
    PreviewCloud &cloud = preview.cloud;
    bool more = false;
    view_model.progress().read_finished_windows([&](std::size_t windows_done) {
        preview.trajectory.add_windows(s, run, windows_done);
        const std::size_t before = cloud.next_window();
        cloud.add_windows(s, run, windows_done, sensor, console);
        if (before < run.windows.size() && cloud.next_window() >= run.windows.size())
            log_info(console) << "point cloud preview: " << s.points() << " points after the odometry";
        more = cloud.next_window() < std::min(windows_done, run.windows.size()) && cloud.next_window() > before;
    });
    return more;
}

// the preview rebuilt from the final trajectory, a few windows per frame; true when more wait
bool RunView::add_final_preview(GuiViewModel &view_model, RunPreview &preview)
{
    if (!preview.rebuild)
        return false;
    const OdometryPipeline &run = view_model.run();
    Session &s = session_of_run(preview);
    const std::size_t before = preview.cloud.next_window();
    preview.cloud.add_windows(s, run, run.windows.size(), get_lidar_imu_lever_arm(view_model.run_config()), view_model.log());
    // a window that can't be read ends it too: a run waiting in the queue must not wait for ever
    if (preview.cloud.next_window() >= run.windows.size() || preview.cloud.next_window() == before)
    {
        preview.rebuild = false;
        log_info(view_model.log()) << "point cloud preview: " << s.points() << " points (final)";
    }
    return preview.rebuild;
}
