#include "laz_file_check.h"

#include <array>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <string_view>
#include <system_error>

bool laz_ends_before_its_points(const std::filesystem::path &file)
{
    std::array<char, 105> header{}; // the public header's first bytes, up to the point format
    std::ifstream in(file, std::ios::binary);
    if (!in.read(header.data(), header.size()) || std::string_view(header.data(), 4) != "LASF")
        return false;
    std::uint32_t points_start = 0;
    std::memcpy(&points_start, header.data() + 96, sizeof(points_start));
    const bool compressed = (header[104] & 0x80) != 0; // compressed points begin with the 8 bytes that say where their chunk table is
    std::error_code ec;
    const std::uintmax_t size = std::filesystem::file_size(file, ec);
    return !ec && size < std::uintmax_t{points_start} + (compressed ? 8 : 0);
}
