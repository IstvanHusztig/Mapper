// Checks the connection to a dLidar (change scan-downloader, tasks 1.1 and 1.2), without the window:
//   dlidar_check <host>          who answers and the encryption agreed on; nothing is logged in
//   dlidar_check <host> <user>   asks for the password (not shown, not stored), lists the scans and reads parts of the
//                                largest point cloud in several ways, about a minute, to measure the speed and how busy
//                                the processor is with it; nothing is saved
#include <sftp_scanner.h>

#define NOMINMAX
#include <windows.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <iostream>
#include <string>
#include <vector>

namespace
{
std::string ask_password()
{
    const HANDLE input = GetStdHandle(STD_INPUT_HANDLE);
    DWORD mode = 0;
    if (!GetConsoleMode(input, &mode))
        return {}; // not typed at a console
    SetConsoleMode(input, mode & ~ENABLE_ECHO_INPUT);
    std::cout << "Password: " << std::flush;
    std::string password;
    std::getline(std::cin, password);
    SetConsoleMode(input, mode);
    std::cout << "\n";
    return password;
}

struct Largest
{
    std::string path;
    std::uint64_t size = 0;
};

// prints the scans; their largest point cloud
Largest list_scans_of(RemoteScanner &scanner)
{
    const std::string root = dlidar_scan_folder;
    Largest largest;
    for (const RemoteEntry &scan : scanner.list(root))
    {
        if (!scan.folder)
            continue;
        std::uint64_t bytes = 0;
        for (const RemoteEntry &file : scanner.list(root + "/" + scan.name))
        {
            bytes += file.size;
            if (file.name.ends_with(".laz") && file.size > largest.size)
                largest = {root + "/" + scan.name + "/" + file.name, file.size};
        }
        std::cout << "  " << scan.name << "  " << bytes / 1000000 << " MB\n";
    }
    return largest;
}

double processor_seconds()
{
    FILETIME made, ended, kernel, user;
    GetThreadTimes(GetCurrentThread(), &made, &ended, &kernel, &user);
    const auto seconds = [](const FILETIME &t) { return (static_cast<double>(t.dwHighDateTime) * 4294967296.0 + t.dwLowDateTime) * 1e-7; };
    return seconds(kernel) + seconds(user);
}

struct Way
{
    const char *ciphers;
    std::size_t part;
};

void measure(RemoteScanner &scanner, const Largest &file, std::uint64_t offset, std::size_t part_size)
{
    constexpr double measured_s = 6.0;
    const auto reader = scanner.open(file.path, offset);
    std::vector<char> part(part_size);
    std::uint64_t got = 0;
    const double busy = processor_seconds();
    const auto start = std::chrono::steady_clock::now();
    double seconds = 0;
    while (seconds < measured_s)
    {
        const std::size_t n = reader->read(part.data(), part.size());
        seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
        got += n;
        if (n == 0)
            break;
    }
    std::printf("%6.1f MB/s, processor %3.0f %%\n", static_cast<double>(got) / 1e6 / std::max(seconds, 1e-3), 100.0 * (processor_seconds() - busy) / std::max(seconds, 1e-3));
}

void check(const char *host, const char *user, const std::string &password)
{
    Largest file;
    {
        SftpScanner scanner(host);
        scanner.login(user, password);
        std::cout << "logged in; scans:\n";
        file = list_scans_of(scanner);
    }
    if (file.path.empty())
        return;
    std::cout << "reading " << file.path << "\n";
    constexpr Way ways[] = {{"", 1 << 20}, {"aes128-ctr", 1 << 20}, {"", 1 << 18}, {"", 1 << 22}};
    constexpr int rounds = 2;
    int k = 0;
    for (int round = 0; round < rounds; round++)
        for (const Way &way : ways) // each at another place of the file: dLidar keeps in memory what was read before
        {
            SftpScanner scanner(host, 22, way.ciphers);
            scanner.login(user, password);
            std::printf("  %-14s %5zu kB: ", way.ciphers[0] ? way.ciphers : "usual", way.part / 1024);
            std::fflush(stdout);
            measure(scanner, file, file.size / (rounds * std::size(ways)) * static_cast<std::uint64_t>(k++), way.part);
        }
}
} // namespace

int main(int argc, char **argv)
{
    if (argc != 2 && argc != 3)
    {
        std::cout << "dlidar_check <host> [<user>]\n";
        return 2;
    }
    const UINT code_page = GetConsoleOutputCP();
    SetConsoleOutputCP(CP_UTF8); // the scans' names
    int result = 0;
    try
    {
        {
            const SftpScanner scanner(argv[1]);
            std::cout << "connected; key " << scanner.host_key().type << " " << scanner.host_key().fingerprint << "\nencryption: " << scanner.methods() << "\n";
        }
        if (argc == 3)
        {
            std::string password = ask_password();
            check(argv[1], argv[2], password);
            SecureZeroMemory(password.data(), password.size());
        }
    }
    catch (const RemoteError &error)
    {
        std::cout << "FAILED: " << error.what() << "\n";
        result = 1;
    }
    SetConsoleOutputCP(code_page);
    return result;
}
