#pragma once

// A file whose content can be forced to the disk. Without that Windows keeps the last seconds written in memory, and after
// a power cut the file can have its full size with nothing in its last part. Tests: tests/scan_copier_test.cpp.

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <memory>

class DurableFile
{
public:
    // keep: what the file holds stays until it is written over; otherwise it begins empty
    DurableFile(const std::filesystem::path &path, bool keep);
    bool is_open() const { return file_ != nullptr; }
    // the next write goes there
    bool go_to(std::uint64_t position);
    // false: the disk is full or gone
    bool write(const char *data, std::size_t size);
    // everything written so far; false as above
    bool force_to_disk();

private:
    struct Close
    {
        void operator()(std::FILE *file) const { std::fclose(file); }
    };
    std::unique_ptr<std::FILE, Close> file_;
};
