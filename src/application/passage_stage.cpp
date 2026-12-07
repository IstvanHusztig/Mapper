#include "passage_stage.h"

PassageFitSummary run_passage_stage(std::vector<Window> &windows, const OdometryConfig &config, PointStore &points, const Imu &imu,
                                    Logger &logger, ProgressReporter &progress, PassageReport *report,
                                    const PassageStageOptions &options)
{
    (void)options;
    (void)windows;
    (void)config;
    (void)points;
    (void)imu;
    (void)report;
    progress.checkpoint();
    PassageFitSummary summary;
    summary.ran = true;
    summary.status = "not built";
    log_warning(logger) << "passage fit: not built in this version (change passage-fit-stage); the loop closure's trajectory stands";
    log_info(logger) << "passage fit summary: not built, 0 stretches, 0 portions";
    return summary;
}
