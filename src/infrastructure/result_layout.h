#pragma once

// The names of a result folder's files, in one place: written by folder_result_sink and the merge of two results, read
// by run_result_folder and saved_result_folder.

#include <cstddef>
#include <optional>
#include <string>
#include <string_view>

namespace result_layout
{

inline constexpr std::string_view chunk_cloud_prefix = "scan_lio_";
inline constexpr const char *merged_cloud = "scan_lio_merged.laz";
inline constexpr const char *poses = "session_poses.mrp";
inline constexpr const char *initial_poses = "session_ini_poses.mri";

inline std::string chunk_cloud(std::size_t chunk) { return std::string(chunk_cloud_prefix) + std::to_string(chunk) + ".laz"; }
inline std::string chunk_trajectory(std::size_t chunk) { return "trajectory_lio_" + std::to_string(chunk) + ".csv"; }

// the <n> of a chunk cloud's name scan_lio_<n>.laz as it is written in the poses file; empty: not such a name
inline std::optional<std::string> chunk_of_cloud(const std::string &name)
{
    if (!name.starts_with(chunk_cloud_prefix) || name.size() < chunk_cloud_prefix.size() + 5)
        return std::nullopt;
    return name.substr(chunk_cloud_prefix.size(), name.size() - chunk_cloud_prefix.size() - 4);
}

}
