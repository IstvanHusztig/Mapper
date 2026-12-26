#include "solve_snapshot_file.h"
#include "odometry_snapshot_file.h"

#include <cstdint>
#include <cstdio>
#include <system_error>

namespace
{
    constexpr std::uint32_t kFormat = 1;

    template <typename T>
    void put(std::ofstream &o, T v)
    {
        o.write(reinterpret_cast<const char *>(&v), sizeof(T));
    }

    void put_string(std::ofstream &o, const std::string &s)
    {
        put<std::uint32_t>(o, static_cast<std::uint32_t>(s.size()));
        o.write(s.data(), static_cast<std::streamsize>(s.size()));
    }

    void put_vector(std::ofstream &o, const Eigen::VectorXd &v)
    {
        for (Eigen::Index i = 0; i < v.size(); i++)
            put<double>(o, v(i));
    }
}

FolderSolveSnapshotSink::FolderSolveSnapshotSink(std::filesystem::path folder, const OdometryConfig &config, std::string prefix, std::string run_name)
    : folder_(std::move(folder)), prefix_(std::move(prefix)), run_name_(std::move(run_name))
{
    char hex[17];
    std::snprintf(hex, sizeof(hex), "%016llx", static_cast<unsigned long long>(odometry_settings_hash(config)));
    settings_hash_ = hex;
}

void FolderSolveSnapshotSink::write(const WindowSolveSnapshotRecord &r)
{
    if (failed_)
        return;
    if (!out_.is_open())
    {
        // a CLI run's output folder is only created when the results are saved, after the odometry
        std::error_code ec;
        std::filesystem::create_directories(folder_, ec);
        out_.open(file(), std::ios::binary | std::ios::trunc);
        if (!out_)
        {
            failed_ = true;
            return;
        }
        out_.write("DMSOLVE1", 8);
        put<std::uint32_t>(out_, kFormat);
        put_string(out_, "odometry");
        // the run: the folder's name (a replay's: and the settings file's, from the prefix)
        std::string run = std::filesystem::absolute(folder_).filename().string();
        if (!prefix_.empty())
            run += "/" + (prefix_.back() == '_' ? prefix_.substr(0, prefix_.size() - 1) : prefix_);
        if (!run_name_.empty())
            run = run_name_;
        put_string(out_, run);
        put_string(out_, settings_hash_);
    }
    const WindowSolveSnapshot &s = r.snapshot;
    put_string(out_, r.stage);
    put<std::int32_t>(out_, r.window);
    put_string(out_, r.state);
    put<double>(out_, r.time_s);
    put_string(out_, s.failure);
    if (s.failure.empty())
    {
        put<std::uint32_t>(out_, static_cast<std::uint32_t>(s.times.size()));
        for (double t : s.times)
            put<double>(out_, t);
        for (int k = 0; k < 3; k++)
            put<double>(out_, s.along(k));
        put<std::uint32_t>(out_, static_cast<std::uint32_t>(s.columns.size()));
        for (const SolveColumn &c : s.columns)
        {
            put_string(out_, c.kind);
            put<std::int32_t>(out_, c.node);
        }
        put<double>(out_, s.lm_factor);
        put<std::uint8_t>(out_, s.turn_defined ? 1 : 0);
        put<std::uint32_t>(out_, static_cast<std::uint32_t>(s.sources.size()));
        for (const SolveSource &src : s.sources)
        {
            put_string(out_, src.name);
            std::uint32_t nnz = 0;
            for (int k = 0; k < src.normal.outerSize(); k++)
                for (Eigen::SparseMatrix<double>::InnerIterator it(src.normal, k); it; ++it)
                    nnz += it.row() <= it.col();
            put<std::uint32_t>(out_, nnz);
            for (int k = 0; k < src.normal.outerSize(); k++)
                for (Eigen::SparseMatrix<double>::InnerIterator it(src.normal, k); it; ++it)
                    if (it.row() <= it.col())
                    {
                        put<std::int32_t>(out_, static_cast<std::int32_t>(it.row()));
                        put<std::int32_t>(out_, static_cast<std::int32_t>(it.col()));
                        put<double>(out_, it.value());
                    }
            put_vector(out_, src.gradient);
        }
        put_vector(out_, s.solved);
        put_vector(out_, s.applied);
        put_vector(out_, s.damping_factor);
        put<std::uint32_t>(out_, static_cast<std::uint32_t>(s.motions.size()));
        for (const Eigen::VectorXd &m : s.motions)
            put_vector(out_, m);
    }
    out_.flush();
    if (!out_)
        failed_ = true;
    else
        records_++;
}

void report_probe_snapshots(const OdometryConfig &config, const FolderSolveSnapshotSink &snapshots, Logger &logger)
{
    const bool asked = config.probe_snapshot_from_s >= 0.0 || config.probe_snapshot_to_s >= 0.0 || !config.probe_snapshot_stages.empty();
    if (!asked)
        return;
    if (!snapshots.ok())
        log_warning(logger) << "probe snapshots: " << snapshots.file().string() << " could not be written (" << snapshots.records()
                            << " records written before)";
    else if (snapshots.records() > 0)
        log_info(logger) << "probe snapshots: " << snapshots.records() << " records in " << snapshots.file().string();
    else
    {
        log_warning(logger) << "probe snapshots: none written: "
                            << (!(config.probe_snapshot_from_s >= 0.0) || !(config.probe_snapshot_to_s >= config.probe_snapshot_from_s)
                                    ? "probe_snapshot_from_s / _to_s is not a range (from >= 0, to >= from)"
                                : !probe_snapshots_wanted(config.probe_snapshot_stages, 0.0, 0.0, "odometry")
                                    ? "probe_snapshot_stages names no stage that writes snapshots (odometry)"
                                    : "no window starts in the range");
    }
}
