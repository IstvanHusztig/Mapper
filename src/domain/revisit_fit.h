#pragma once

// The revisit fit (change passage-fit-stage, design D1, D4, D8).
//
// Here so far: the state exchange's arrays (tools/revisit_fit.py write_state_file / read_state_file; the file itself is
// read and written by the infrastructure, src/infrastructure/passage_state_file).

#include <cstdint>
#include <string>
#include <utility>
#include <vector>

// ---- the state exchange's arrays ----------------------------------------------------------------------------------
struct RevisitStateArray
{
    char type = 'd';                  // 'd' float64, 'q' int64, 'i' int32, 'B' uint8
    std::vector<std::uint64_t> shape;
    std::vector<double> f;            // 'd'
    std::vector<std::int64_t> q;      // 'q', 'i', 'B' (widened)
    std::size_t size() const { return type == 'd' ? f.size() : q.size(); }
};

struct RevisitStateFile
{
    std::vector<std::pair<std::string, RevisitStateArray>> arrays; // in the file's order
    const RevisitStateArray *find(const std::string &name) const;
    void put(const std::string &name, std::vector<std::uint64_t> shape, std::vector<double> values);
    void put_int(const std::string &name, std::vector<std::uint64_t> shape, std::vector<std::int64_t> values, char type = 'q');
};
