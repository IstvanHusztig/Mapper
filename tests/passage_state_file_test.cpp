#include <doctest/doctest.h>

#include "passage_state_file.h"

#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

namespace
{
    // the bytes tools/revisit_fit.py's write_state_file gives for these arrays (tests/test_revisit_fit.py,
    // StateFile.test_the_bytes_are_the_ones_dmapper_reads holds the same string): theta float64 (2, 3) pi, 1/3, -0.0,
    // 5e-324, 1e308, -2.5; ids int64 (-1, 2^40); cells int32 (2, 1) -7, 3; flags uint8 0, 255; empty float64 (0, 3)
    const char *PYTHON_BYTES =
        "444d5053544154450100000005000000050000007468657461640202000000000000000300000000000000182d4454fb210940555555555555d53f0000"
        "0000000000800100000000000000a0c8eb85f3cce17f00000000000004c00300000069647371010200000000000000ffffffffffffffff000000000001"
        "00000500000063656c6c73690202000000000000000100000000000000f9ffffff0300000005000000666c6167734201020000000000000000ff050000"
        "00656d707479640200000000000000000300000000000000";

    std::vector<char> bytes_of(const char *hex)
    {
        std::vector<char> out;
        for (std::size_t i = 0; hex[i] && hex[i + 1]; i += 2)
            out.push_back(static_cast<char>(std::stoi(std::string(hex + i, 2), nullptr, 16)));
        return out;
    }

    std::vector<char> read_bytes(const std::filesystem::path &p)
    {
        std::ifstream f(p, std::ios::binary);
        return std::vector<char>(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
    }

    bool same_bits(double a, double b)
    {
        return std::memcmp(&a, &b, sizeof(double)) == 0;
    }

    RevisitStateFile the_arrays()
    {
        RevisitStateFile s;
        s.put("theta", {2, 3}, {3.141592653589793, 1.0 / 3.0, -0.0, 5e-324, 1e308, -2.5});
        s.put_int("ids", {2}, {-1, 1LL << 40});
        s.put_int("cells", {2, 1}, {-7, 3}, 'i');
        s.put_int("flags", {2}, {0, 255}, 'B');
        s.put("empty", {0, 3}, {});
        return s;
    }
} // namespace

TEST_CASE("passage state file: the arrays written are the bytes the Python writes, and read back bit for bit")
{
    const std::filesystem::path p = std::filesystem::temp_directory_path() / "dmapper_passage_state_test.bin";
    std::string error;
    REQUIRE(write_passage_state(p.string(), the_arrays(), error));
    CHECK(read_bytes(p) == bytes_of(PYTHON_BYTES));

    // the Python's bytes read: every value bit for bit, the types and shapes as written
    {
        std::ofstream f(p, std::ios::binary | std::ios::trunc);
        const std::vector<char> b = bytes_of(PYTHON_BYTES);
        f.write(b.data(), static_cast<std::streamsize>(b.size()));
    }
    RevisitStateFile r;
    REQUIRE(read_passage_state(p.string(), r, error));
    const RevisitStateFile w = the_arrays();
    REQUIRE(r.arrays.size() == w.arrays.size());
    for (std::size_t k = 0; k < w.arrays.size(); k++)
    {
        CAPTURE(w.arrays[k].first);
        CHECK(r.arrays[k].first == w.arrays[k].first);
        const RevisitStateArray &a = r.arrays[k].second, &b = w.arrays[k].second;
        CHECK(a.type == b.type);
        CHECK(a.shape == b.shape);
        CHECK(a.q == b.q);
        REQUIRE(a.f.size() == b.f.size());
        for (std::size_t i = 0; i < a.f.size(); i++)
            CHECK(same_bits(a.f[i], b.f[i]));
    }
    REQUIRE(r.find("theta") != nullptr);
    CHECK(r.find("nothing") == nullptr);
    std::filesystem::remove(p);
}

TEST_CASE("passage state file: a file of another kind, or cut short, is refused with its name")
{
    const std::filesystem::path p = std::filesystem::temp_directory_path() / "dmapper_passage_state_bad.bin";
    std::string error;
    RevisitStateFile r;
    {
        std::ofstream f(p, std::ios::binary | std::ios::trunc);
        f << "NOTSTATE and more";
    }
    CHECK_FALSE(read_passage_state(p.string(), r, error));
    CHECK(error.find("not a state file") != std::string::npos);
    {
        const std::vector<char> b = bytes_of(PYTHON_BYTES);
        std::ofstream f(p, std::ios::binary | std::ios::trunc);
        f.write(b.data(), static_cast<std::streamsize>(b.size() - 20));
    }
    CHECK_FALSE(read_passage_state(p.string(), r, error));
    CHECK(error.find(p.string()) != std::string::npos);
    CHECK_FALSE(read_passage_state((p.string() + ".missing"), r, error));
    CHECK(error.find("cannot be opened") != std::string::npos);
    std::filesystem::remove(p);
}

// code-review R46: sizes read from the file are bounded by the file before anything is allocated
TEST_CASE("passage state file: an array larger than the file, or bytes after the last array, is refused without allocating")
{
    namespace fs = std::filesystem;
    const fs::path file = fs::temp_directory_path() / "lidar_odometry_tests_passage_state_huge.bin";
    RevisitStateFile good;
    RevisitStateArray a;
    a.type = 'd';
    a.shape = {3};
    a.f = {1.0, 2.0, 3.0};
    good.arrays.emplace_back("x", a);
    std::string error;
    REQUIRE(write_passage_state(file.string(), good, error));
    std::string bytes;
    {
        std::ifstream in(file, std::ios::binary);
        bytes.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
    }
    // the one shape value (the 8 bytes before the 24 bytes of data) replaced by 2^61, and by 2^32
    REQUIRE(bytes.size() > 32);
    for (const std::uint64_t huge : {std::uint64_t(1) << 61, std::uint64_t(1) << 32})
    {
        std::string damaged = bytes;
        std::memcpy(damaged.data() + damaged.size() - 32, &huge, 8);
        std::ofstream(file, std::ios::binary) << damaged;
        RevisitStateFile read;
        CHECK_FALSE(read_passage_state(file.string(), read, error));
        CHECK(error.find("larger than the file") != std::string::npos);
    }
    std::ofstream(file, std::ios::binary) << bytes << "junk";
    RevisitStateFile read;
    CHECK_FALSE(read_passage_state(file.string(), read, error));
    CHECK(error.find("bytes after the last array") != std::string::npos);
    std::ofstream(file, std::ios::binary) << bytes;
    CHECK(read_passage_state(file.string(), read, error));
    fs::remove(file);
}
