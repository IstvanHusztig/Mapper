#include "overview_file.h"

#include <cstdint>
#include <cstring>
#include <fstream>
#include <random>
#include <string>
#include <system_error>
#include <type_traits>
#include <vector>

namespace fs = std::filesystem;

namespace
{
    constexpr char MAGIC[8] = {'D', 'M', 'O', 'V', 'I', 'E', 'W', '1'};
    constexpr std::uint32_t FORMAT_VERSION = 2; // 2: both reflectivities, as recorded and normalized
    // one point on disk: x, y, z, reflectivity (float), time (double)
    constexpr std::size_t POINT_BYTES = 4 * sizeof(float) + sizeof(double);

    struct Out
    {
        std::ofstream &s;
        template <typename T>
        void put(const T &v)
        {
            static_assert(std::is_trivially_copyable_v<T>);
            s.write(reinterpret_cast<const char *>(&v), sizeof(T));
        }
        void text(const std::string &v)
        {
            put<std::uint64_t>(v.size());
            s.write(v.data(), static_cast<std::streamsize>(v.size()));
        }
    };

    struct In
    {
        std::ifstream &s;
        std::uint64_t left; // bytes not yet read: no count read from the file can ask for more
        template <typename T>
        T get()
        {
            static_assert(std::is_trivially_copyable_v<T>);
            T v{};
            if (left < sizeof(T))
                throw std::runtime_error("the file ends early");
            s.read(reinterpret_cast<char *>(&v), sizeof(T));
            if (!s)
                throw std::runtime_error("the file ends early");
            left -= sizeof(T);
            return v;
        }
        std::uint64_t count(std::uint64_t bytes_each)
        {
            const auto n = get<std::uint64_t>();
            if (bytes_each > 0 && n > left / bytes_each)
                throw std::runtime_error("a count larger than the file");
            return n;
        }
        std::string text()
        {
            std::string v(count(1), '\0');
            s.read(v.data(), static_cast<std::streamsize>(v.size()));
            if (!s)
                throw std::runtime_error("the file ends early");
            left -= v.size();
            return v;
        }
    };

    void write_key(Out &o, const OverviewKey &k)
    {
        o.put<std::int32_t>(k.rule_version);
        o.put(k.finest_m);
        o.put(k.coarsest_m);
        o.put(k.max_points);
        o.put<std::uint64_t>(k.rule.size());
        for (const double v : k.rule)
            o.put(v);
        o.put<std::uint64_t>(k.sources.size());
        for (const OverviewSource &s : k.sources)
        {
            o.text(s.file);
            o.put(s.bytes);
            o.put(s.modified);
        }
    }

    OverviewKey read_key(In &in)
    {
        OverviewKey k;
        k.rule_version = in.get<std::int32_t>();
        k.finest_m = in.get<double>();
        k.coarsest_m = in.get<double>();
        k.max_points = in.get<std::uint64_t>();
        k.rule.resize(in.count(sizeof(double)));
        for (double &v : k.rule)
            v = in.get<double>();
        k.sources.resize(in.count(8 + 2 * sizeof(std::int64_t)));
        for (OverviewSource &s : k.sources)
        {
            s.file = in.text();
            s.bytes = in.get<std::int64_t>();
            s.modified = in.get<std::int64_t>();
        }
        return k;
    }
}

fs::path overview_file_path(const fs::path &result_folder) { return result_folder / "overview" / "overview.bin"; }

bool write_overview_file(const fs::path &file, const OverviewKey &key, const SavedOverview &v, std::string &why)
{
    std::error_code ec;
    fs::create_directories(file.parent_path(), ec);
    if (ec)
    {
        why = "cannot make " + file.parent_path().string() + ": " + ec.message();
        return false;
    }
    // a name of its own, so that two programs opening the same result at once never write into one file (master review
    // of 9f5c0945); the last rename wins, each file whole
    std::random_device random;
    const fs::path temporary = fs::path(file).concat("." + std::to_string(random()) + std::to_string(random()) + ".writing");
    {
        std::ofstream s(temporary, std::ios::binary | std::ios::trunc);
        if (!s)
        {
            why = "cannot write " + temporary.string();
            return false;
        }
        Out o{s};
        s.write(MAGIC, sizeof(MAGIC));
        o.put(FORMAT_VERSION);
        write_key(o, key);
        o.put<std::uint64_t>(v.points_read);
        o.put<std::uint64_t>(v.fine_points);
        for (int k = 0; k < 3; k++)
        {
            o.put(v.grids_m[k]);
            o.put<std::uint64_t>(v.cells[k]);
            o.put<std::uint64_t>(v.kept[k]);
        }
        o.put<std::uint8_t>(v.capped ? 1 : 0);
        o.text(v.shape);
        o.put<std::uint64_t>(v.coverage.size());
        for (const std::string &line : v.coverage)
            o.text(line);
        o.put<std::uint64_t>(v.cloud.size());
        std::vector<char> block(v.cloud.size() * POINT_BYTES);
        for (std::size_t i = 0; i < v.cloud.size(); i++)
        {
            const SavedPoint &p = v.cloud[i];
            const float f[3] = {p.position.x(), p.position.y(), p.position.z()};
            const std::uint16_t r[2] = {p.reflectivity, p.normalized};
            char *b = block.data() + i * POINT_BYTES;
            std::memcpy(b, f, sizeof(f));
            std::memcpy(b + sizeof(f), r, sizeof(r));
            std::memcpy(b + sizeof(f) + sizeof(r), &p.time_s, sizeof(double));
        }
        s.write(block.data(), static_cast<std::streamsize>(block.size()));
        s.flush();
        if (!s)
        {
            why = "writing " + temporary.string() + " failed";
            s.close();
            fs::remove(temporary, ec);
            return false;
        }
    }
    fs::rename(temporary, file, ec);
    if (ec)
    {
        why = "cannot rename " + temporary.string() + ": " + ec.message();
        fs::remove(temporary, ec);
        return false;
    }
    return true;
}

std::optional<SavedOverview> read_overview_file(const fs::path &file, const OverviewKey &key, std::string &why)
{
    std::error_code ec;
    const auto size = fs::file_size(file, ec);
    if (ec)
    {
        why = "no saved overview";
        return std::nullopt;
    }
    std::ifstream s(file, std::ios::binary);
    if (!s)
    {
        why = "the saved overview cannot be opened";
        return std::nullopt;
    }
    try
    {
        In in{s, size};
        char magic[sizeof(MAGIC)] = {};
        if (size < sizeof(MAGIC))
            throw std::runtime_error("not an overview file");
        s.read(magic, sizeof(magic));
        in.left -= sizeof(MAGIC);
        if (!s || std::memcmp(magic, MAGIC, sizeof(MAGIC)) != 0)
            throw std::runtime_error("not an overview file");
        if (in.get<std::uint32_t>() != FORMAT_VERSION)
        {
            why = "the saved overview is of another format";
            return std::nullopt;
        }
        const OverviewKey saved_key = read_key(in);
        OverviewKey without_cap = saved_key;
        without_cap.max_points = key.max_points;
        if (!(without_cap == key))
        {
            why = "the saved overview was built with other grids or rule, or from other chunk clouds";
            return std::nullopt;
        }
        SavedOverview v;
        v.points_read = in.get<std::uint64_t>();
        v.fine_points = in.get<std::uint64_t>();
        for (int k = 0; k < 3; k++)
        {
            v.grids_m[k] = in.get<double>();
            v.cells[k] = in.get<std::uint64_t>();
            v.kept[k] = in.get<std::uint64_t>();
        }
        v.capped = in.get<std::uint8_t>() != 0;
        v.shape = in.text();
        v.coverage.resize(in.count(8));
        for (std::string &line : v.coverage)
            line = in.text();
        // the points as one block (one read, not five a point: the full L2 result's 3 M points took 3.5 s)
        v.cloud.resize(in.count(POINT_BYTES));
        std::vector<char> block(v.cloud.size() * POINT_BYTES);
        s.read(block.data(), static_cast<std::streamsize>(block.size()));
        if (!s)
            throw std::runtime_error("the file ends early");
        in.left -= block.size();
        for (std::size_t i = 0; i < v.cloud.size(); i++)
        {
            const char *b = block.data() + i * POINT_BYTES;
            float f[3];
            std::uint16_t r[2];
            std::memcpy(f, b, sizeof(f));
            std::memcpy(r, b + sizeof(f), sizeof(r));
            v.cloud[i].position = Eigen::Vector3f(f[0], f[1], f[2]);
            v.cloud[i].reflectivity = r[0];
            v.cloud[i].normalized = r[1];
            std::memcpy(&v.cloud[i].time_s, b + sizeof(f) + sizeof(r), sizeof(double));
        }
        if (in.left != 0)
            throw std::runtime_error("bytes after its end");
        if (!overview_serves(saved_key, v.cloud.size(), v.capped, key))
        {
            why = "the saved overview was built for another most points (" + std::to_string(saved_key.max_points) + ", now " +
                  std::to_string(key.max_points) + ")";
            return std::nullopt;
        }
        return v;
    }
    catch (const std::exception &e)
    {
        why = std::string("the saved overview is damaged: ") + e.what();
        return std::nullopt;
    }
}
