#pragma once

// SHA-256 (FIPS 180-4), the hash `certutil -hashfile <file> SHA256` and `sha256sum` print, so that anybody can check a
// file against a result without dMapper.

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>

class Sha256
{
public:
    void add(const void *data, std::size_t size);
    // the hash of everything added, 64 hexadecimal digits; nothing may be added after it
    std::string hex();

private:
    void block(const unsigned char *data);

    std::array<std::uint32_t, 8> state_{0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};
    std::array<unsigned char, 64> rest_{};
    std::size_t rest_size_ = 0;
    std::uint64_t bytes_ = 0;
};

// the file's hash; none when it can't be read, or when `stop` was set meanwhile
std::optional<std::string> sha256_of_file(const std::filesystem::path &file, const std::atomic<bool> *stop = nullptr);
