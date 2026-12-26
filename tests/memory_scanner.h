#pragma once

// A dLidar in memory for the Downloader's tests: folders of files, which a test changes between two calls.

#include <remote_scanner.h>

#include <algorithm>
#include <cstring>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

struct MemoryScanner : RemoteScanner
{
    struct Folder
    {
        std::int64_t modified_s = 0;
        std::map<std::string, std::string> files; // name and content
    };
    std::string root = "PointCloudDump";
    std::map<std::string, Folder> scans;
    std::vector<std::string> listed, opened; // what was asked for ("path@offset")
    std::function<void()> before_read;       // may throw: the connection is lost
    std::function<void()> before_list;       // the same

    std::vector<RemoteEntry> list(const std::string &folder) override
    {
        if (before_list)
            before_list();
        listed.push_back(folder);
        std::vector<RemoteEntry> entries;
        if (folder == root)
        {
            for (const auto &[name, scan] : scans)
                entries.push_back({name, true, 0, scan.modified_s});
            entries.push_back({"lidar0001.laz", false, 5, 1}); // a scan of an old build, directly in the root
            return entries;
        }
        for (const auto &[name, content] : scan_at(folder.substr(root.size() + 1)).files)
            entries.push_back({name, false, content.size(), 0});
        return entries;
    }

    std::unique_ptr<RemoteReader> open(const std::string &path, std::uint64_t offset) override
    {
        opened.push_back(path + "@" + std::to_string(offset));
        const std::size_t slash = path.rfind('/');
        const auto &files = scan_at(path.substr(root.size() + 1, slash - root.size() - 1)).files;
        const auto file = files.find(path.substr(slash + 1));
        if (file == files.end())
            throw RemoteError(RemoteError::Kind::NotFound, path);
        return std::make_unique<Reader>(*this, file->second.substr(static_cast<std::size_t>(offset)));
    }

private:
    struct Reader : RemoteReader
    {
        Reader(MemoryScanner &s, std::string c) : scanner(s), content(std::move(c)) {}
        std::size_t read(char *to, std::size_t size) override
        {
            if (scanner.before_read)
                scanner.before_read();
            const std::size_t got = std::min({size, content.size() - at, most});
            std::memcpy(to, content.data() + at, got);
            at += got;
            return got;
        }
        static constexpr std::size_t most = 1000; // as the network gives it: in pieces
        MemoryScanner &scanner;
        std::string content;
        std::size_t at = 0;
    };
    const Folder &scan_at(const std::string &name) const
    {
        const auto scan = scans.find(name);
        if (scan == scans.end())
            throw RemoteError(RemoteError::Kind::NotFound, name);
        return scan->second;
    }
};
