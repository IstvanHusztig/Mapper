#include "durable_file.h"

#ifdef _WIN32
#include <io.h>
#include <share.h>
#else
#include <unistd.h>
#endif

DurableFile::DurableFile(const std::filesystem::path &path, bool keep)
{
#ifdef _WIN32
    file_.reset(_wfsopen(path.c_str(), keep ? L"r+b" : L"wb", _SH_DENYWR));
#else
    file_.reset(std::fopen(path.c_str(), keep ? "r+b" : "wb"));
#endif
}

bool DurableFile::go_to(std::uint64_t position)
{
#ifdef _WIN32
    return _fseeki64(file_.get(), static_cast<long long>(position), SEEK_SET) == 0;
#else
    return fseeko(file_.get(), static_cast<off_t>(position), SEEK_SET) == 0;
#endif
}

bool DurableFile::write(const char *data, std::size_t size)
{
    return std::fwrite(data, 1, size, file_.get()) == size && std::fflush(file_.get()) == 0;
}

bool DurableFile::force_to_disk()
{
    if (std::fflush(file_.get()) != 0)
        return false;
#ifdef _WIN32
    return _commit(_fileno(file_.get())) == 0;
#else
    return fsync(fileno(file_.get())) == 0;
#endif
}
