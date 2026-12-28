#include "scan_copier.h"

#include "durable_file.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <fstream>
#include <iterator>
#include <string_view>
#include <thread>
#include <vector>

namespace fs = std::filesystem;

namespace
{
constexpr std::string_view part_ending = ".part";
constexpr std::size_t part_bytes = 1 << 20;
constexpr std::uint64_t forced_every = part_read_again / 2; // to the disk, so that what is read again covers the rest

bool is_part(const fs::path &folder) { return folder.filename().string().ends_with(part_ending); }

std::uint64_t size_of(const fs::path &file)
{
    std::error_code none;
    const auto size = fs::file_size(file, none);
    return none ? 0 : size;
}

std::vector<fs::path> folders_in(const fs::path &destination)
{
    std::vector<fs::path> folders;
    std::error_code error;
    for (fs::directory_iterator it(destination, error), end; !error && it != end; it.increment(error))
        if (std::error_code none; it->is_directory(none))
            folders.push_back(it->path());
    return folders;
}

// a folder's scan is this one by its beginning, which no other scan has
bool same_beginning(const RemoteScan &scan, const fs::path &folder)
{
    if (!scan.began_ns || scan.files.empty())
        return false;
    std::ifstream file(folder / scan.files.front().name, std::ios::binary);
    const std::string text((std::istreambuf_iterator<char>(file)), {});
    return began_of(text) == scan.began_ns;
}

bool all_sizes_match(const RemoteScan &scan, const fs::path &folder)
{
    return std::all_of(scan.files.begin(), scan.files.end(), [&](const RemoteFile &file) {
        std::error_code none;
        return fs::exists(folder / file.name, none) && size_of(folder / file.name) == file.size;
    });
}

// an earlier copy of this scan that was interrupted
std::optional<fs::path> interrupted_copy(const RemoteScan &scan, const fs::path &destination)
{
    for (const fs::path &folder : folders_in(destination))
        if (is_part(folder) && same_beginning(scan, folder))
            return folder;
    return std::nullopt;
}

fs::path free_name(const fs::path &destination, const std::string &name, std::string_view ending)
{
    for (int number = 1;; ++number)
    {
        const std::string tried = number == 1 ? name : name + " (" + std::to_string(number) + ")";
        const fs::path path = destination / (tried + std::string(ending));
        if (!fs::exists(path))
            return path;
    }
}

template <class T> T read_at(std::ifstream &file, std::uint64_t at)
{
    T value{};
    file.seekg(static_cast<std::streamoff>(at));
    file.read(reinterpret_cast<char *>(&value), sizeof(T));
    return value;
}

// A power cut just after saving can leave a LAZ cut off on dLidar that looks finished. A whole one ends with the table of
// its chunks, whose place stands before the first point; LASzip itself crashes when it looks for a table that is missing.
bool has_its_end(const fs::path &laz)
{
    constexpr std::uint64_t points_offset_at = 96; // in the LAS header
    std::ifstream file(laz, std::ios::binary);
    const std::uint64_t size = size_of(laz);
    const auto points = read_at<std::uint32_t>(file, points_offset_at);
    auto table = read_at<std::int64_t>(file, points);
    if (table == -1 && size > 8) // written without going back: the place stands at the very end
        table = read_at<std::int64_t>(file, size - 8);
    if (!file || table <= static_cast<std::int64_t>(points) || static_cast<std::uint64_t>(table) + 8 > size)
        return false;
    const auto version = read_at<std::uint32_t>(file, static_cast<std::uint64_t>(table));
    const auto chunks = read_at<std::uint32_t>(file, static_cast<std::uint64_t>(table) + 4);
    return file && version == 0 && chunks > 0;
}

// How much of its k-th file an interrupted copy has for certain. A file is forced to the disk before the next one begins.
std::uint64_t certain_bytes(const RemoteScan &scan, std::size_t k, const fs::path &part, std::uint64_t read_again, const WrittenHere *written)
{
    const std::uint64_t have = size_of(part / scan.files[k].name), size = scan.files[k].size;
    if (have > size) // not a beginning of this file
        return 0;
    if (have == size && k + 1 < scan.files.size() && fs::exists(part / scan.files[k + 1].name))
        return size;
    if (written)
        if (const auto here = written->find(part / scan.files[k].name); here != written->end())
            return std::min(here->second, have);
    return have > read_again ? have - read_again : 0;
}

// The file on the PC while it is copied. In written only what is forced to the disk counts, also when the copy is
// interrupted: a drive taken out afterwards then holds it.
class CopyTarget
{
public:
    // have: how much of it is there for certain; what follows is written over, so that a copy interrupted once more has not
    // less than before
    CopyTarget(const fs::path &path, const RemoteFile &file, std::uint64_t have, WrittenHere *written)
        : path_(path), out_(path, fs::exists(path) && size_of(path) <= file.size), have_(have), forced_(have), written_(written)
    {
        if (!out_.is_open() || !out_.go_to(have))
            throw CopyError("\"" + path_.string() + "\" can't be written.");
        note_forced();
    }
    std::uint64_t have() const { return have_; }

    void write(const char *data, std::size_t size)
    {
        check(out_.write(data, size));
        have_ += size;
        if (have_ - forced_ >= forced_every)
            force();
    }

    void force()
    {
        check(out_.force_to_disk());
        forced_ = have_;
        note_forced();
    }

    // the copy ends before its time: what is written so far is kept if the disk takes it
    void interrupted()
    {
        if (!disk_failed_ && out_.force_to_disk())
        {
            forced_ = have_;
            note_forced();
        }
        else if (written_) // what was written just before may be lost as well: the next Start reads it again
            written_->erase(path_);
    }

private:
    void note_forced()
    {
        if (written_)
            (*written_)[path_] = forced_;
    }
    void check(bool done)
    {
        if (done)
            return;
        disk_failed_ = true;
        throw CopyError("\"" + path_.string() + "\" can't be written: is the disk full?");
    }

    fs::path path_;
    DurableFile out_;
    std::uint64_t have_, forced_;
    WrittenHere *written_;
    bool disk_failed_ = false;
};

void copy_the_rest(RemoteReader &reader, const RemoteFile &file, CopyTarget &target, std::uint64_t before, const CopyHooks &hooks)
{
    std::vector<char> part(part_bytes);
    while (target.have() < file.size)
    {
        if (hooks.checkpoint)
            hooks.checkpoint();
        const std::size_t got = reader.read(part.data(), part.size());
        if (got == 0)
            throw CopyError(file.name + " ended early: it was changed on dLidar meanwhile. List the scans again.");
        target.write(part.data(), got);
        if (hooks.progress)
            hooks.progress(before + target.have());
    }
    target.force();
}

// have: as in CopyTarget
void copy_file(RemoteScanner &scanner, const std::string &from, const RemoteFile &file, const fs::path &to, std::uint64_t have,
               std::uint64_t before, const CopyHooks &hooks)
{
    if (have == file.size && fs::exists(to))
        return;
    CopyTarget target(to, file, have, hooks.written);
    const auto reader = scanner.open(from, have);
    try
    {
        copy_the_rest(*reader, file, target, before, hooks);
    }
    catch (...)
    {
        target.interrupted();
        throw;
    }
}

// Windows refuses to rename a folder for a moment while a virus scanner or the search reads a new file in it
void rename_patiently(const fs::path &from, const fs::path &to)
{
    std::error_code error;
    for (int attempt = 0; attempt < 20; ++attempt)
    {
        fs::rename(from, to, error);
        if (!error)
            return;
        std::this_thread::sleep_for(std::chrono::milliseconds(250));
    }
    throw CopyError("The copy is complete, but its folder \"" + from.string() + "\" could not be renamed (" + error.message() + ").");
}
// a name Windows keeps for a device, with any ending: "CON", "com1.old"
bool names_a_device(const std::string &name)
{
    std::string device = name.substr(0, name.find('.'));
    std::transform(device.begin(), device.end(), device.begin(), [](char c) { return c >= 'a' && c <= 'z' ? static_cast<char>(c - 32) : c; });
    static constexpr std::array<std::string_view, 4> devices = {"CON", "PRN", "AUX", "NUL"};
    const bool numbered = device.size() == 4 && (device.starts_with("COM") || device.starts_with("LPT")) && device[3] >= '1' && device[3] <= '9';
    return numbered || std::find(devices.begin(), devices.end(), device) != devices.end();
}
} // namespace

std::string safe_folder_name(const std::string &name)
{
    std::string safe;
    for (const char c : name)
        safe += static_cast<unsigned char>(c) < 32 || std::string_view("<>:\"/\\|?*").find(c) != std::string_view::npos ? '_' : c;
    while (!safe.empty() && (safe.back() == '.' || safe.back() == ' '))
        safe.pop_back();
    if (safe.empty())
        return "scan";
    if (names_a_device(safe))
        safe = "_" + safe;
    if (safe.ends_with(part_ending)) // it would look like an unfinished copy
        safe += "_";
    return safe;
}

std::optional<fs::path> copy_already_there(const RemoteScan &scan, const fs::path &destination)
{
    if (!scan.can_be_fetched())
        return std::nullopt;
    for (const fs::path &folder : folders_in(destination))
        if (!is_part(folder) && all_sizes_match(scan, folder) && (!scan.began_ns || same_beginning(scan, folder)))
            return folder;
    return std::nullopt;
}

std::uint64_t bytes_to_copy(const RemoteScan &scan, const fs::path &destination, std::uint64_t read_again, const WrittenHere *written)
{
    if (copy_already_there(scan, destination))
        return 0;
    std::uint64_t bytes = scan.bytes();
    if (const auto part = interrupted_copy(scan, destination))
        for (std::size_t k = 0; k < scan.files.size(); ++k)
            bytes -= certain_bytes(scan, k, *part, read_again, written);
    return bytes;
}

std::uint64_t room_needed(const RemoteScan &scan, const fs::path &destination)
{
    if (copy_already_there(scan, destination))
        return 0;
    std::uint64_t bytes = scan.bytes();
    if (const auto part = interrupted_copy(scan, destination))
        for (const RemoteFile &file : scan.files)
            bytes -= std::min(size_of(*part / file.name), file.size);
    return bytes;
}

fs::path copy_scan(RemoteScanner &scanner, const std::string &root, const RemoteScan &scan, const fs::path &destination,
                   const CopyHooks &hooks)
{
    if (!scan.can_be_fetched())
        throw CopyError(scan.problem);
    if (const auto there = copy_already_there(scan, destination))
        return *there;
    const std::string name = safe_folder_name(scan.name);
    const auto interrupted = interrupted_copy(scan, destination);
    const fs::path part = interrupted ? *interrupted : free_name(destination, name, part_ending);
    std::error_code error;
    fs::create_directories(part, error);
    if (error)
        throw CopyError("The folder \"" + part.string() + "\" can't be made (" + error.message() + ").");
    std::uint64_t before = 0;
    for (std::size_t k = 0; k < scan.files.size(); ++k)
    {
        const RemoteFile &file = scan.files[k];
        const std::uint64_t have = certain_bytes(scan, k, part, hooks.read_again, hooks.written);
        copy_file(scanner, root + "/" + scan.name + "/" + file.name, file, part / file.name, have, before, hooks);
        before += file.size;
    }
    if (!all_sizes_match(scan, part))
        throw CopyError("The copied files don't have the sizes they have on dLidar.");
    if (!has_its_end(part / scan.files.back().name))
    {
        fs::remove(part / scan.files.back().name, error); // or the next Start would find it copied
        throw CopyError("The point cloud is damaged: its end is missing. The next Start copies it again. If this message comes back, "
                        "the scan is damaged on dLidar.");
    }
    const fs::path whole = free_name(destination, name, "");
    rename_patiently(part, whole);
    return whole;
}
