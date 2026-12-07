#include "passage_state_file.h"

#include <bit>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <vector>

static_assert(std::endian::native == std::endian::little, "the state file is little-endian and read as it lies");

namespace
{
    constexpr char MAGIC[8] = {'D', 'M', 'P', 'S', 'T', 'A', 'T', 'E'};
    constexpr std::uint32_t VERSION = 1;

    std::size_t item_size(char type)
    {
        switch (type)
        {
        case 'd':
        case 'q':
            return 8;
        case 'i':
            return 4;
        case 'B':
            return 1;
        default:
            return 0;
        }
    }

    template <typename T>
    bool take(std::ifstream &f, T &v)
    {
        return static_cast<bool>(f.read(reinterpret_cast<char *>(&v), sizeof(T)));
    }
} // namespace

bool read_passage_state(const std::string &path, RevisitStateFile &out, std::string &error)
{
    out.arrays.clear();
    std::ifstream f(path, std::ios::binary);
    if (!f)
    {
        error = path + ": cannot be opened";
        return false;
    }
    char magic[8];
    std::uint32_t version = 0, count = 0;
    if (!f.read(magic, 8) || std::memcmp(magic, MAGIC, 8) != 0)
    {
        error = path + ": not a state file (no DMPSTATE)";
        return false;
    }
    if (!take(f, version) || !take(f, count) || version != VERSION)
    {
        error = path + ": state file version " + std::to_string(version) + ", this reader knows " + std::to_string(VERSION);
        return false;
    }
    // the bytes left in the file bound every size read from it (a damaged file must be refused, not allocated for)
    const auto bytes_left = [&]() -> std::uint64_t
    {
        const std::streampos here = f.tellg();
        f.seekg(0, std::ios::end);
        const std::streampos end = f.tellg();
        f.seekg(here);
        return here < 0 || end < here ? 0 : static_cast<std::uint64_t>(end - here);
    };
    for (std::uint32_t k = 0; k < count; k++)
    {
        std::uint32_t name_length = 0;
        if (!take(f, name_length) || name_length > 4096)
        {
            error = path + ": damaged at array " + std::to_string(k);
            return false;
        }
        std::string name(name_length, '\0');
        char type = 0;
        std::uint8_t ndim = 0;
        if (!f.read(name.data(), name_length) || !take(f, type) || !take(f, ndim) || item_size(type) == 0)
        {
            error = path + ": damaged at array " + std::to_string(k);
            return false;
        }
        RevisitStateArray a;
        a.type = type;
        a.shape.resize(ndim);
        std::uint64_t n = 1;
        for (std::uint8_t d = 0; d < ndim; d++)
        {
            if (!take(f, a.shape[d]))
            {
                error = path + ": damaged at array " + name;
                return false;
            }
            // n * item_size must stay within the bytes left: checked without overflow, dimension by dimension
            const std::uint64_t most = bytes_left() / item_size(type);
            if (a.shape[d] != 0 && n > most / a.shape[d])
            {
                error = path + ": damaged: array " + name + " is larger than the file";
                return false;
            }
            n *= a.shape[d];
        }
        if (n > bytes_left() / item_size(type))
        {
            error = path + ": damaged: array " + name + " is larger than the file";
            return false;
        }
        std::vector<char> raw(static_cast<std::size_t>(n) * item_size(type));
        if (!raw.empty() && !f.read(raw.data(), static_cast<std::streamsize>(raw.size())))
        {
            error = path + ": cut short in array " + name;
            return false;
        }
        if (type == 'd')
        {
            a.f.resize(static_cast<std::size_t>(n));
            std::memcpy(a.f.data(), raw.data(), raw.size());
        }
        else
        {
            a.q.resize(static_cast<std::size_t>(n));
            for (std::size_t i = 0; i < a.q.size(); i++)
            {
                if (type == 'q')
                {
                    std::int64_t v;
                    std::memcpy(&v, raw.data() + 8 * i, 8);
                    a.q[i] = v;
                }
                else if (type == 'i')
                {
                    std::int32_t v;
                    std::memcpy(&v, raw.data() + 4 * i, 4);
                    a.q[i] = v;
                }
                else
                    a.q[i] = static_cast<unsigned char>(raw[i]);
            }
        }
        out.arrays.emplace_back(std::move(name), std::move(a));
    }
    if (bytes_left() != 0)
    {
        error = path + ": damaged: bytes after the last array";
        return false;
    }
    return true;
}

bool write_passage_state(const std::string &path, const RevisitStateFile &arrays, std::string &error)
{
    std::ofstream f(path, std::ios::binary);
    if (!f)
    {
        error = path + ": cannot be written";
        return false;
    }
    const std::uint32_t count = static_cast<std::uint32_t>(arrays.arrays.size());
    f.write(MAGIC, 8);
    f.write(reinterpret_cast<const char *>(&VERSION), 4);
    f.write(reinterpret_cast<const char *>(&count), 4);
    for (const auto &[name, a] : arrays.arrays)
    {
        if (item_size(a.type) == 0)
        {
            error = path + ": array " + name + " has no type";
            return false;
        }
        const std::uint32_t length = static_cast<std::uint32_t>(name.size());
        const std::uint8_t ndim = static_cast<std::uint8_t>(a.shape.size());
        f.write(reinterpret_cast<const char *>(&length), 4);
        f.write(name.data(), static_cast<std::streamsize>(name.size()));
        f.write(&a.type, 1);
        f.write(reinterpret_cast<const char *>(&ndim), 1);
        for (const std::uint64_t s : a.shape)
            f.write(reinterpret_cast<const char *>(&s), 8);
        if (a.type == 'd')
            f.write(reinterpret_cast<const char *>(a.f.data()), static_cast<std::streamsize>(8 * a.f.size()));
        else
            for (const std::int64_t v : a.q)
            {
                if (a.type == 'q')
                    f.write(reinterpret_cast<const char *>(&v), 8);
                else if (a.type == 'i')
                {
                    const std::int32_t w = static_cast<std::int32_t>(v);
                    f.write(reinterpret_cast<const char *>(&w), 4);
                }
                else
                {
                    const unsigned char w = static_cast<unsigned char>(v);
                    f.write(reinterpret_cast<const char *>(&w), 1);
                }
            }
    }
    if (!f)
    {
        error = path + ": writing failed";
        return false;
    }
    return true;
}
