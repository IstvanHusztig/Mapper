#pragma once

// log_iteration_convergence: after how many iterations a window's poses settled, and where a looser limit would have
// stopped, in the log and for the iteration table. Only reads: the iterations are the same with it off.

#include "run_reporting.h"
#include "window_work.h"

#include <vector>

// when the window settled, and the row of every iteration; after: the window after each iteration
void keep_convergence(WindowOptimization &result, const std::vector<IterationState> &after, const Window &window);

// the window's line in the log, and its rows kept in the carry for the run's summary
void log_iteration_convergence(int i, const OdometryConfig &params, const WindowOptimization &optimization, WindowLoopCarry &carry, Logger &logger);

// the distribution over all windows (at least one)
void log_convergence_summary(const std::vector<IterationConvergence> &convergence, Logger &logger);
