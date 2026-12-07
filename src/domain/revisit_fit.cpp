#include "revisit_fit.h"

const RevisitStateArray *RevisitStateFile::find(const std::string &name) const
{
    for (const auto &[n, a] : arrays)
        if (n == name)
            return &a;
    return nullptr;
}

void RevisitStateFile::put(const std::string &name, std::vector<std::uint64_t> shape, std::vector<double> values)
{
    RevisitStateArray a;
    a.type = 'd';
    a.shape = std::move(shape);
    a.f = std::move(values);
    arrays.emplace_back(name, std::move(a));
}

void RevisitStateFile::put_int(const std::string &name, std::vector<std::uint64_t> shape, std::vector<std::int64_t> values, char type)
{
    RevisitStateArray a;
    a.type = type;
    a.shape = std::move(shape);
    a.q = std::move(values);
    arrays.emplace_back(name, std::move(a));
}
