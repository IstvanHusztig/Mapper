#include "run_view.h"

#include "gui_view_model.h"

#include "result_places.h"

#include <lidar_odometry.h>
#include <loop_closure.h>

#include <algorithm>
#include <map>
#include <cmath>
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
            found[k].lidar = readings->at_rest ? LidarHold::AtRest : loop_window_weak(readings, rule) ? LidarHold::NotHeld : LidarHold::Held;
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
        session.add_point({p.position, p.reflectivity, static_cast<float>(p.time_s - start), 0.0f,
                           i < result.cloud_levels.size() ? result.cloud_levels[i] : std::uint8_t{255}});
    }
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
            session.windows[k].lidar = w.readings->at_rest ? LidarHold::AtRest : loop_window_weak(w.readings, rule) ? LidarHold::NotHeld : LidarHold::Held;
    }
    // the places to check (per-term-probes 10.3), located on their nodes
    const ResultPlaces found = places_of(result);
    session.places.clear();
    session.places_note = found.note;
    std::map<int, std::size_t> index_of; // window number -> index into session.windows
    for (std::size_t k = 0; k < result.windows.size(); k++)
        index_of[result.windows[k].window] = k;
    for (const ResultPlace &r : found.places)
    {
        ScenePlace place;
        place.id = r.place.id;
        place.words = r.words;
        const auto first = index_of.find(r.place.first_window), last = index_of.find(r.place.last_window);
        if (first == index_of.end() || last == index_of.end())
            continue;
        place.first_window = first->second;
        place.last_window = last->second;
        Eigen::Vector3f sum = Eigen::Vector3f::Zero();
        std::size_t count = 0;
        for (const TrajectoryNode &n : session.nodes())
            if (n.window >= place.first_window && n.window <= place.last_window)
            {
                sum += n.position;
                count++;
            }
        if (count > 0)
        {
            place.located = true;
            place.centre = sum / static_cast<float>(count);
            for (const TrajectoryNode &n : session.nodes())
                if (n.window >= place.first_window && n.window <= place.last_window)
                    place.radius_m = std::max(place.radius_m, (n.position - place.centre).norm());
        }
        session.places.push_back(std::move(place));
    }
}

void RunView::clear(const std::string &recording)
{
    session().name = recording;
    cloud_.clear(session());
    trajectory_.clear(session());
    session().windows.clear();
    session().places.clear();
    session().places_note.clear();
    scene_.pick.reset();
    final_pending_ = false;
}

bool RunView::update(GuiViewModel &view_model)
{
    const bool running = view_model.running();
    const OdometryPipeline &run = view_model.run();
    Logger &console = view_model.log();
    const Eigen::Vector3d sensor = get_lidar_imu_lever_arm(view_model.run_config());
    if (was_running_ && !running)
    {
        // the run has ended: the final (post-processed) trajectory at once, from the run
        trajectory_.clear(session());
        trajectory_.add_windows(session(), run, run.windows.size());
        // only now: the run writes the verdicts at the odometry's end. The settings are still the run's, none can be
        // loaded while it goes.
        session().windows = found_windows(run.windows, run.state.window_verdicts, loop_odometry_rule(view_model.run_config()));
        // a saved run is then shown through the result loader, as when it is opened later (the preview stays until it
        // is read); a run that saved nothing rebuilds its preview from the point store
        const RunStatus status = view_model.status();
        run_result_open_ = status.state == RunState::Finished && status.summary ? view_model.open_result(status.summary->folder) : 0;
        if (run_result_open_ == 0)
        {
            cloud_.clear(session());
            final_pending_ = true;
        }
    }
    was_running_ = running;

    // a saved result read since the last frame: shown in place of what was there
    if (!running)
    {
        const GuiViewModel::ShownResult shown = view_model.shown_result();
        if (shown.result && shown.number != shown_result_)
        {
            shown_result_ = shown.number;
            run_result_open_ = 0;
            cloud_.clear(session());
            final_pending_ = false;
            scene_.pick.reset();
            show_saved_result(session(), *shown.result);
            shown_start_s_ = shown.result->trajectory.empty() ? 0.0 : shown.result->trajectory.front().time_s;
            log_info(console) << "result view: " << shown.result->name << " shown (" << session().points() << " points, "
                              << session().nodes().size() << " nodes)";
        }
        // the run's own result will not come: it failed, or another open or a refused run overtook it and nothing took
        // its place. The preview is rebuilt from the final trajectory instead, so the cloud is never the odometry's under
        // the loop-closed trajectory (master reviews)
        if (run_result_open_ != 0 && !view_model.result_pending(run_result_open_))
        {
            run_result_open_ = 0;
            cloud_.clear(session());
            final_pending_ = true;
        }
    }

    // the marked sections loaded or dropped since the last frame
    if (!running && shown_result_ != 0)
    {
        const GuiViewModel::SectionChanges changes = view_model.take_sections(shown_result_);
        for (const std::uint64_t id : changes.dropped)
            session().drop_section(id);
        for (const std::shared_ptr<const GuiViewModel::LoadedSection> &loaded : changes.added)
        {
            SectionCloud section;
            section.id = loaded->id;
            section.from_s = static_cast<float>(loaded->from_s - shown_start_s_);
            section.to_s = static_cast<float>(loaded->to_s - shown_start_s_);
            section.points.reserve(loaded->points.size());
            for (const SavedPoint &p : loaded->points)
                section.points.push_back({p.position, p.reflectivity, static_cast<float>(p.time_s - shown_start_s_), 0.0f});
            session().add_section(std::move(section));
        }
    }

    bool more = false;
    if (running)
    {
        // only windows the odometry has finished, and only while it runs (no stage change meanwhile)
        view_model.progress().read_finished_windows([&](std::size_t windows_done) {
            trajectory_.add_windows(session(), run, windows_done);
            const std::size_t before = cloud_.next_window();
            cloud_.add_windows(session(), run, windows_done, sensor, console);
            if (before < run.windows.size() && cloud_.next_window() >= run.windows.size())
                log_info(console) << "point cloud preview: " << session().points() << " points after the odometry";
            more = cloud_.next_window() < std::min(windows_done, run.windows.size()) && cloud_.next_window() > before;
        });
    }
    else if (final_pending_)
    {
        const std::size_t before = cloud_.next_window();
        cloud_.add_windows(session(), run, run.windows.size(), sensor, console);
        if (cloud_.next_window() >= run.windows.size())
        {
            final_pending_ = false;
            log_info(console) << "point cloud preview: " << session().points() << " points (final)";
        }
        more = final_pending_ && cloud_.next_window() > before;
    }
    return more;
}
