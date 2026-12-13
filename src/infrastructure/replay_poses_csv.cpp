#include "replay_poses_csv.h"

#include <fstream>
#include <iomanip>
#include <sstream>

namespace
{
    constexpr const char *kHeader = "window,node,time_s,x,y,z,r00,r01,r02,r10,r11,r12,r20,r21,r22,undetermined";
}

bool write_replay_poses(const std::filesystem::path &file, const std::vector<ReplayWindowPoses> &windows, std::string &why)
{
    std::error_code ec;
    if (file.has_parent_path())
        std::filesystem::create_directories(file.parent_path(), ec);
    std::ofstream out(file, std::ios::binary);
    if (!out)
    {
        why = file.string() + ": cannot be written";
        return false;
    }
    out << kHeader << "\n" << std::setprecision(17);
    for (const ReplayWindowPoses &w : windows)
        for (std::size_t n = 0; n < w.poses.size(); n++)
        {
            const Eigen::Vector3d t = w.poses[n].translation();
            out << w.window << "," << n << "," << (n < w.times.size() ? w.times[n] : 0.0) << "," << t.x() << "," << t.y() << "," << t.z();
            for (int r = 0; r < 3; r++)
                for (int c = 0; c < 3; c++)
                    out << "," << w.poses[n].linear()(r, c);
            out << "," << (w.undetermined ? 1 : 0) << "\n";
        }
    if (!out)
    {
        why = file.string() + ": writing failed";
        return false;
    }
    return true;
}

bool read_replay_poses(const std::filesystem::path &file, std::vector<ReplayWindowPoses> &windows, std::string &why)
{
    windows.clear();
    std::ifstream in(file, std::ios::binary);
    if (!in)
    {
        why = file.string() + ": cannot be read";
        return false;
    }
    std::string line;
    if (!std::getline(in, line) || (line.empty() ? line : line.substr(0, line.find_last_not_of("\r") + 1)) != kHeader)
    {
        why = file.string() + ": not a replay's window_poses.csv (header " + kHeader + ")";
        return false;
    }
    int line_number = 1;
    while (std::getline(in, line))
    {
        line_number++;
        if (!line.empty() && line.back() == '\r')
            line.pop_back();
        if (line.empty())
            continue;
        std::stringstream s(line);
        std::string cell;
        std::vector<double> v;
        while (std::getline(s, cell, ','))
        {
            try
            {
                std::size_t used = 0;
                v.push_back(std::stod(cell, &used));
                if (used != cell.size())
                    throw std::invalid_argument("");
            }
            catch (const std::exception &)
            {
                why = file.string() + ":" + std::to_string(line_number) + ": '" + cell + "' is not a number";
                return false;
            }
        }
        if (v.size() != 16)
        {
            why = file.string() + ":" + std::to_string(line_number) + ": 16 values expected";
            return false;
        }
        const int window = static_cast<int>(v[0]);
        if (windows.empty() || windows.back().window != window)
            windows.push_back({window, {}, {}});
        Eigen::Affine3d p = Eigen::Affine3d::Identity();
        for (int r = 0; r < 3; r++)
            for (int c = 0; c < 3; c++)
                p.linear()(r, c) = v[6 + 3 * r + c];
        p.translation() = Eigen::Vector3d(v[3], v[4], v[5]);
        windows.back().times.push_back(v[2]);
        windows.back().undetermined = windows.back().undetermined || v[15] != 0.0;
        windows.back().poses.push_back(p);
    }
    return true;
}
