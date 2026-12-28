#pragma once

// Copies a scan from dLidar into a folder on the PC (change scan-downloader, D6): into "<name>.part" first, which gets its
// final name only when it is whole, goes on where an earlier copy stopped, and overwrites nothing.
// Tests: tests/scan_copier_test.cpp.

#include <remote_scans.h>

#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>

// why a scan could not be copied, in words for the user; the other scans can still go on
class CopyError : public std::runtime_error
{
    using std::runtime_error::runtime_error;
};

// The last part an interrupted copy wrote is read again: after a power cut it can be empty although the size is right.
inline constexpr std::uint64_t part_read_again = 64ull << 20;

// How far this program has written each file and forced it to the disk since it started. Neither a power cut nor a drive
// taken out can have emptied that, so a copy interrupted by a lost connection goes on exactly there and not part_read_again
// before it. After a failed write the file is not in it.
using WrittenHere = std::map<std::filesystem::path, std::uint64_t>;

struct CopyHooks
{
    // the scan's bytes on the PC so far, after every part read
    std::function<void(std::uint64_t)> progress;
    // Between two parts: it may wait there, or end the copy by an exception; what is copied stays for the next time.
    std::function<void()> checkpoint;
    std::uint64_t read_again = part_read_again; // smaller in the tests
    WrittenHere *written = nullptr;             // kept by the caller from copy to copy
};

// dLidar's name as a folder name Windows accepts
std::string safe_folder_name(const std::string &name);
// the folder in destination that already holds this scan whole, whatever its name
std::optional<std::filesystem::path> copy_already_there(const RemoteScan &scan, const std::filesystem::path &destination);
// how much of it is still to be copied: less than its size if an earlier copy was interrupted
std::uint64_t bytes_to_copy(const RemoteScan &scan, const std::filesystem::path &destination, std::uint64_t read_again = part_read_again,
                            const WrittenHere *written = nullptr);
// how much more room it takes on the disk: what is read again takes none
std::uint64_t room_needed(const RemoteScan &scan, const std::filesystem::path &destination);
// The scan's folder on the PC. One already there is returned as it is. Throws CopyError, RemoteError, or what the
// checkpoint throws.
std::filesystem::path copy_scan(RemoteScanner &scanner, const std::string &root, const RemoteScan &scan,
                                const std::filesystem::path &destination, const CopyHooks &hooks);
