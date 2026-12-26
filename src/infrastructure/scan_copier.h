#pragma once

// Copies a scan from dLidar into a folder on the PC (change scan-downloader, D6): into "<name>.part" first, which gets its
// final name only when it is whole, goes on where an earlier copy stopped, and overwrites nothing.
// Tests: tests/scan_copier_test.cpp.

#include <remote_scans.h>

#include <cstdint>
#include <filesystem>
#include <functional>
#include <optional>
#include <stdexcept>
#include <string>

// why a scan could not be copied, in words for the user; the other scans can still go on
class CopyError : public std::runtime_error
{
    using std::runtime_error::runtime_error;
};

struct CopyHooks
{
    // the scan's bytes on the PC so far, after every part read
    std::function<void(std::uint64_t)> progress;
    // Between two parts: it may wait there, or end the copy by an exception; what is copied stays for the next time.
    std::function<void()> checkpoint;
};

// dLidar's name as a folder name Windows accepts
std::string safe_folder_name(const std::string &name);
// the folder in destination that already holds this scan whole, whatever its name
std::optional<std::filesystem::path> copy_already_there(const RemoteScan &scan, const std::filesystem::path &destination);
// how much of it is still to be copied: less than its size if an earlier copy was interrupted
std::uint64_t bytes_to_copy(const RemoteScan &scan, const std::filesystem::path &destination);
// The scan's folder on the PC. One already there is returned as it is. Throws CopyError, RemoteError, or what the
// checkpoint throws.
std::filesystem::path copy_scan(RemoteScanner &scanner, const std::string &root, const RemoteScan &scan,
                                const std::filesystem::path &destination, const CopyHooks &hooks);
