#include "recording_hashes.h"

#include "sha256.h"

#include <filesystem>
#include <system_error>
#include <utility>

namespace fs = std::filesystem;

namespace
{
    std::vector<RecordedFile> hashed(const std::vector<std::pair<const char *, fs::path>> &named, const std::atomic<bool> &stop)
    {
        std::vector<RecordedFile> out;
        for (const auto &[role, file] : named)
        {
            std::error_code error;
            const std::uint64_t bytes = fs::file_size(file, error);
            const std::optional<std::string> hash = sha256_of_file(file, &stop);
            if (error || !hash)
                return {};
            out.push_back({role, file.filename().string(), bytes, *hash});
        }
        return out;
    }
}

RecordingHashes::RecordingHashes(const RecordingFiles &files)
{
    std::vector<std::pair<const char *, fs::path>> named;
    for (std::size_t i = 0; i < files.pair_count(); i++)
    {
        named.emplace_back("lidar", files.laz[i]);
        named.emplace_back("imu", files.csv[i]);
    }
    worker_ = std::thread([this, named = std::move(named)] { files_ = hashed(named, stop_); });
}

RecordingHashes::~RecordingHashes()
{
    stop_ = true;
    if (worker_.joinable())
        worker_.join();
}

std::vector<RecordedFile> RecordingHashes::wait()
{
    if (worker_.joinable())
        worker_.join();
    return files_;
}
