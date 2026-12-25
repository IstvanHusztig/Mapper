#include "odometry_timing_log.h"

#include <iomanip>

namespace
{
    // one line per phase, with its share of the odometry time
    void log_phase_time(Logger &logger, const char *name, const PhaseTime &t, double total_s)
    {
        auto msg = log_info(logger);
        msg << "timing   " << std::left << std::setw(20) << name << std::right << std::fixed << std::setprecision(1) << std::setw(8) << t.seconds
            << " s " << std::setw(5) << (total_s > 0.0 ? 100.0 * t.seconds / total_s : 0.0) << " %";
        if (t.calls > 0)
            msg << " " << std::setw(8) << t.calls << " calls " << std::setprecision(3) << std::setw(9) << 1000.0 * t.seconds / t.calls << " ms";
    }
}

void log_odometry_timing(const OdometryTiming &t, double total_s, size_t n_windows, Logger &logger)
{
    log_info(logger) << "timing odometry breakdown over " << n_windows << " windows, " << std::fixed << std::setprecision(1) << total_s << " s:";
    const ScanToMapTiming &lm = t.lm;
    log_phase_time(logger, "lm setup", lm.setup, total_s);
    log_phase_time(logger, "lm ndt_indoor", lm.ndt_indoor, total_s);
    log_phase_time(logger, "lm ndt_outdoor", lm.ndt_outdoor, total_s);
    log_phase_time(logger, "lm motion_terms", lm.motion_terms, total_s);
    log_phase_time(logger, "lm assembly", lm.assembly, total_s);
    log_phase_time(logger, "lm covariance_solve", lm.covariance_solve, total_s);
    log_phase_time(logger, "lm solve", lm.solve, total_s);
    log_phase_time(logger, "lm update", lm.update, total_s);
    const double lm_named = lm.setup.seconds + lm.ndt_indoor.seconds + lm.ndt_outdoor.seconds + lm.motion_terms.seconds +
                            lm.assembly.seconds + lm.covariance_solve.seconds + lm.solve.seconds + lm.update.seconds;
    // the rest of run_lm_iterations: the loop around the calls and the end of each call, where its matrices are freed
    log_phase_time(logger, "lm other", PhaseTime{t.lm_iterations.seconds - lm_named, 0}, total_s);
    log_phase_time(logger, "lm_iterations", t.lm_iterations, total_s);
    log_phase_time(logger, "point_load", t.point_load, total_s);
    log_phase_time(logger, "preview", t.preview, total_s);
    log_phase_time(logger, "add_to_map", t.add_to_map, total_s);
    log_phase_time(logger, "window_total", t.window_total, total_s);
    const double named = t.lm_iterations.seconds + t.point_load.seconds + t.preview.seconds + t.add_to_map.seconds;
    log_phase_time(logger, "other", PhaseTime{total_s - named, 0}, total_s);
}

void log_solver_analyses(const ScanToMapWorkspace &workspace, Logger &logger)
{
    log_info(logger) << "timing   cholesky analyses: covariance " << workspace.covariance.analyses() << " in " << workspace.covariance.calls()
                     << " solves, damped " << workspace.damped.analyses() << " in " << workspace.damped.calls() << " solves";
}
