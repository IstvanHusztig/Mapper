#pragma once

// A dLidar reached over the network, as the Downloader sees it (application layer; change scan-downloader, D2): folders to
// list and files to read. Nothing here can write, rename or delete. Adapter: SftpScanner; tests use one in memory.

#include <cstddef>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

// the folder of the scans under the login's home, unless the network says another one
inline constexpr const char *dlidar_scan_folder = "PointCloudDump";

struct RemoteEntry
{
    std::string name; // UTF-8, as dLidar has it
    bool folder = false;
    std::uint64_t size = 0;
    std::int64_t modified_s = 0; // Unix seconds, by dLidar's clock

    bool operator==(const RemoteEntry &) const = default;
};

class RemoteError : public std::runtime_error
{
public:
    enum class Kind
    {
        NotReached, // no such host, nothing answers
        Refused,    // user name or password
        NotFound,   // the folder or file is not there (renamed or deleted meanwhile)
        Lost,       // the connection ended
        Other
    };
    RemoteError(Kind kind, const std::string &message) : std::runtime_error(message), kind_(kind) {}
    Kind kind() const { return kind_; }

private:
    Kind kind_;
};

// one file, read from a place on to its end
class RemoteReader
{
public:
    virtual ~RemoteReader() = default;
    // up to size bytes; 0 at the end of the file. Throws RemoteError.
    virtual std::size_t read(char *to, std::size_t size) = 0;
};

// Paths are relative to the login's home folder, with "/". All functions throw RemoteError. One thread at a time.
class RemoteScanner
{
public:
    virtual ~RemoteScanner() = default;
    // without "." and ".."
    virtual std::vector<RemoteEntry> list(const std::string &folder) = 0;
    // a reader must not outlive its scanner
    virtual std::unique_ptr<RemoteReader> open(const std::string &path, std::uint64_t offset) = 0;
};
