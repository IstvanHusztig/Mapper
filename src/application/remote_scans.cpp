#include "remote_scans.h"

#include <algorithm>
#include <charconv>
#include <string_view>

namespace
{
// saving reads the points twice before the LAZ grows: this long without growth it still counts as saving
constexpr double quiet_s = 60.0;

bool all_digits(std::string_view text)
{
    return !text.empty() && std::all_of(text.begin(), text.end(), [](char c) { return c >= '0' && c <= '9'; });
}

// NNNN of "<before>NNNN<after>", or empty if the name isn't of that form
std::string number_in(std::string_view name, std::string_view before, std::string_view after)
{
    if (name.size() <= before.size() + after.size() || !name.starts_with(before) || !name.ends_with(after))
        return {};
    const std::string_view number = name.substr(before.size(), name.size() - before.size() - after.size());
    return all_digits(number) ? std::string(number) : std::string();
}

bool is_point_cloud(const std::string &name) { return !number_in(name, "lidar", ".laz").empty(); }
bool is_unsaved_points(const std::string &name) { return !number_in(name, "points_temp", ".bin").empty(); }

std::string read_small_file(RemoteScanner &scanner, const std::string &path)
{
    constexpr std::size_t most = 1 << 20;
    const auto reader = scanner.open(path, 0);
    std::string text;
    char part[4096];
    while (text.size() < most)
    {
        const std::size_t got = reader->read(part, sizeof(part));
        if (got == 0)
            break;
        text.append(part, got);
    }
    return text;
}
} // namespace

std::uint64_t RemoteScan::bytes() const
{
    std::uint64_t sum = 0;
    for (const RemoteFile &file : files)
        sum += file.size;
    return sum;
}

RemoteScan judge_scan(const RemoteEntry &folder, const std::vector<RemoteEntry> &files)
{
    RemoteScan scan;
    scan.name = folder.name;
    scan.modified_s = folder.modified_s;
    std::vector<RemoteFile> clouds, imus, timings;
    bool unfinished = false;
    for (const RemoteEntry &file : files)
    {
        if (file.folder)
            continue;
        if (is_point_cloud(file.name))
            clouds.push_back({file.name, file.size});
        else if (!number_in(file.name, "imu", ".csv").empty())
            imus.push_back({file.name, file.size});
        else if (!number_in(file.name, "timing", ".json").empty())
            timings.push_back({file.name, file.size});
        unfinished = unfinished || is_unsaved_points(file.name);
    }
    if (unfinished)
        scan.problem = "Not finished: it is being recorded, or it was interrupted and dLidar completes it at its next start.";
    else if (clouds.empty())
        scan.problem = "It has no point cloud.";
    else if (imus.empty())
        scan.problem = "It has no IMU file.";
    else if (clouds.size() > 1 || imus.size() > 1)
        scan.problem = "The folder holds more than one recording.";
    if (!scan.problem.empty())
        return scan;
    if (timings.size() == 1)
        scan.files.push_back(timings.front());
    scan.files.push_back(imus.front());
    scan.files.push_back(clouds.front());
    return scan;
}

std::optional<std::int64_t> began_of(const std::string &timing_json)
{
    static constexpr std::string_view key = "\"epoch_offset_ns\"";
    std::size_t at = timing_json.find(key);
    if (at == std::string::npos)
        return std::nullopt;
    at = timing_json.find_first_not_of(" \t\r\n:", at + key.size());
    if (at == std::string::npos)
        return std::nullopt;
    std::int64_t value = 0;
    const auto [end, error] = std::from_chars(timing_json.data() + at, timing_json.data() + timing_json.size(), value);
    if (error != std::errc() || value <= 0)
        return std::nullopt;
    return value;
}

std::vector<RemoteScan> list_scans(RemoteScanner &scanner, const std::string &root)
{
    std::vector<RemoteScan> scans;
    for (const RemoteEntry &folder : scanner.list(root))
    {
        if (!folder.folder || folder.name.starts_with("."))
            continue;
        try
        {
            const std::string path = root + "/" + folder.name;
            RemoteScan scan = judge_scan(folder, scanner.list(path));
            if (scan.files.size() == 3) // the timing file is the first
                scan.began_ns = began_of(read_small_file(scanner, path + "/" + scan.files.front().name));
            scans.push_back(std::move(scan));
        }
        catch (const RemoteError &error)
        {
            if (error.kind() != RemoteError::Kind::NotFound)
                throw;
            // renamed or deleted from the phone just now: the next listing has it right
        }
    }
    std::sort(scans.begin(), scans.end(), [](const RemoteScan &a, const RemoteScan &b) {
        return a.modified_s != b.modified_s ? a.modified_s > b.modified_s : a.name < b.name;
    });
    return scans;
}

bool RecordingWatch::grown(const Folder &before, const Folder &now) const
{
    return std::any_of(now.written.begin(), now.written.end(), [&](const auto &file) {
        const auto was = before.written.find(file.first);
        return was == before.written.end() || file.second > was->second;
    });
}

// The files of an unfinished recording, none of a finished one. All of them, not the points alone: with the sensor's dome
// covered no point is written, but the IMU's file goes on growing. nullopt: renamed or deleted from the phone just now
std::optional<std::map<std::string, std::uint64_t>> RecordingWatch::files_written(RemoteScanner &scanner, const std::string &folder) const
{
    std::map<std::string, std::uint64_t> written;
    bool cloud = false, unsaved = false;
    try
    {
        for (const RemoteEntry &file : scanner.list(root_ + "/" + folder))
        {
            if (file.folder)
                continue;
            written[file.name] = file.size;
            cloud = cloud || is_point_cloud(file.name);
            unsaved = unsaved || is_unsaved_points(file.name);
        }
    }
    catch (const RemoteError &error)
    {
        if (error.kind() != RemoteError::Kind::NotFound)
            throw;
        return std::nullopt;
    }
    if (cloud && !unsaved)
        written.clear();
    return written;
}

bool RecordingWatch::look(RemoteScanner &scanner, double now_s)
{
    std::map<std::string, Folder> now;
    for (const RemoteEntry &entry : scanner.list(root_))
    {
        if (!entry.folder || entry.name.starts_with("."))
            continue;
        // A folder's time changes when a file is made or removed in it: only those, and the unfinished recordings,
        // are listed again. A copy goes on between two looks, so they must be quick.
        const auto known = folders_.find(entry.name);
        Folder folder{entry.modified_s, {}};
        if (known == folders_.end() || known->second.modified_s != entry.modified_s || !known->second.written.empty())
        {
            auto written = files_written(scanner, entry.name);
            if (!written)
                continue;
            folder.written = std::move(*written);
            if (looked_ && grown(known == folders_.end() ? Folder{} : known->second, folder))
                recording_[entry.name] = now_s;
        }
        now[entry.name] = std::move(folder);
    }
    folders_ = std::move(now);
    looked_ = true;
    std::erase_if(recording_, [&](const auto &r) {
        const auto folder = folders_.find(r.first);
        return folder == folders_.end() || folder->second.written.empty() || now_s - r.second > quiet_s;
    });
    return !recording_.empty();
}
