#include "planned_stages.h"

std::vector<RunStage> planned_stages(const OdometryConfig &config)
{
    std::vector<RunStage> stages = {RunStage::Loading, RunStage::Odometry};
    if (config.use_loop_closure)
        stages.push_back(RunStage::LoopClosure);
    if (config.use_passage_fit)
        stages.push_back(RunStage::PassageFit);
    if (config.use_consistency && config.num_constistency_iter > 0)
        stages.push_back(RunStage::Consistency);
    stages.push_back(RunStage::Saving);
    return stages;
}
