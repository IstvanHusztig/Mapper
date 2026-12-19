#include "iteration_table_csv.h"

#include <cmath>
#include <fstream>
#include <system_error>

void save_iteration_table(const std::filesystem::path &folder, const std::string &prefix, const std::vector<WindowIteration> &rows, Logger &logger)
{
    if (rows.empty())
        return;
    std::error_code ec;
    std::filesystem::create_directories(folder, ec); // a run's folder is made when its result is saved
    const std::filesystem::path file = folder / (prefix + "window_iterations.csv");
    std::ofstream out(file, std::ios::binary);
    out.precision(9);
    out << "window,iteration,duration_s,step_m,step_rad,step_mps,to_go_m,to_go_rad,to_go_mps,to_go_along_m,lm_factor,delta\n";
    for (const WindowIteration &r : rows)
    {
        out << r.window << ',' << r.iteration << ',' << r.duration_s << ',';
        if (std::isfinite(r.step.m))
            out << r.step.m << ',' << r.step.rad << ',' << r.step.mps;
        else
            out << ",,";
        out << ',' << r.to_go.m << ',' << r.to_go.rad << ',' << r.to_go.mps << ',' << r.to_go_along_m << ',' << r.lm_factor << ',' << r.delta << '\n';
    }
    out.flush();
    if (out)
        log_info(logger) << "iteration table written to " << file.string() << " (" << rows.size() << " rows)";
    else
        log_warning(logger) << "the iteration table " << file.string() << " could not be written";
}
