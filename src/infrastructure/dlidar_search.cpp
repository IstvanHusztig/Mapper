#include "dlidar_search.h"

#include <algorithm>
#include <map>
#include <mutex>
#include <utility>

std::string folder_announced(const std::string &path)
{
    constexpr const char *usual = "PointCloudDump";
    const bool climbs = path == ".." || path.starts_with("../") || path.ends_with("/..") || path.find("/../") != std::string::npos;
    if (path.empty() || path.front() == '/' || path.front() == '~' || climbs || path.find('\\') != std::string::npos)
        return usual;
    return path;
}

bool newer_rules(const std::string &version)
{
    return !version.empty() && version != "1"; // dLidar's docs/recordings-download.md, version 1
}

std::string station_name(const std::string &instance)
{
    return instance.substr(0, instance.find("._dlidar._tcp"));
}

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <winsock2.h>
#include <windows.h>

#include <windns.h>
#include <ws2tcpip.h>

#include <filesystem>
#include <memory>
#include <string_view>

namespace
{
constexpr const wchar_t *service = L"_dlidar._tcp.local";

std::string utf8_of(const wchar_t *text)
{
    const std::u8string name = std::filesystem::path(text ? text : L"").u8string();
    return std::string(name.begin(), name.end());
}

// What was found. Windows can still call back after a search was cancelled, so this lives as long as the program.
struct Findings
{
    std::mutex mutex;
    std::function<void()> changed;
    std::map<std::string, FoundScanner> by_instance;
    DNS_SERVICE_CANCEL browsing{};
};
Findings &findings()
{
    static Findings *const all = new Findings; // never destroyed: see above
    return *all;
}

void tell_changed()
{
    std::lock_guard<std::mutex> lock(findings().mutex);
    if (findings().changed)
        findings().changed();
}

FoundScanner scanner_of(const DNS_SERVICE_INSTANCE &instance)
{
    FoundScanner found{station_name(utf8_of(instance.pszInstanceName)), utf8_of(instance.pszHostName), folder_announced("")};
    if (found.host.empty() && instance.ip4Address)
    {
        in_addr address;
        address.s_addr = *instance.ip4Address;
        char text[INET_ADDRSTRLEN] = "";
        found.host = inet_ntop(AF_INET, &address, text, sizeof(text)) ? text : "";
    }
    for (DWORD k = 0; k < instance.dwPropertyCount; k++)
    {
        const std::wstring_view key = instance.keys[k] ? instance.keys[k] : L"";
        if (key == L"path")
            found.folder = folder_announced(utf8_of(instance.values[k]));
        else if (key == L"v")
            found.newer = newer_rules(utf8_of(instance.values[k]));
    }
    return found;
}

// one instance's host name and texts
void WINAPI resolved(DWORD status, PVOID, PDNS_SERVICE_INSTANCE given)
{
    if (!given)
        return;
    const std::unique_ptr<DNS_SERVICE_INSTANCE, decltype(&DnsServiceFreeInstance)> instance(given, DnsServiceFreeInstance);
    if (status != ERROR_SUCCESS)
        return;
    const FoundScanner found = scanner_of(*instance);
    if (found.host.empty())
        return;
    {
        std::lock_guard<std::mutex> lock(findings().mutex);
        findings().by_instance[utf8_of(instance->pszInstanceName)] = found;
    }
    tell_changed();
}

void resolve(const wchar_t *instance)
{
    std::wstring name = instance;
    DNS_SERVICE_RESOLVE_REQUEST request{};
    request.Version = DNS_QUERY_REQUEST_VERSION1;
    request.QueryName = name.data();
    request.pResolveCompletionCallback = resolved;
    static DNS_SERVICE_CANCEL unused; // it ends by itself
    DnsServiceResolve(&request, &unused);
}

void WINAPI browsed(DWORD status, PVOID, PDNS_RECORD records_given)
{
    if (!records_given)
        return;
    const auto given = reinterpret_cast<PDNS_RECORDW>(records_given); // wide in any case; the header's type follows UNICODE
    const auto free_records = [](PDNS_RECORDW r) { DnsRecordListFree(r, DnsFreeRecordList); };
    const std::unique_ptr<DNS_RECORDW, decltype(free_records)> records(given, free_records);
    if (status != ERROR_SUCCESS)
        return;
    for (const DNS_RECORDW *r = records.get(); r; r = r->pNext)
    {
        if (r->wType != DNS_TYPE_PTR || !r->Data.PTR.pNameHost)
            continue;
        if (r->dwTtl > 0)
        {
            resolve(r->Data.PTR.pNameHost);
            continue;
        }
        { // it says goodbye
            std::lock_guard<std::mutex> lock(findings().mutex);
            findings().by_instance.erase(utf8_of(r->Data.PTR.pNameHost));
        }
        tell_changed();
    }
}
} // namespace

DlidarSearch::DlidarSearch(std::function<void()> changed)
{
    std::lock_guard<std::mutex> lock(findings().mutex);
    findings().changed = std::move(changed);
}

DlidarSearch::~DlidarSearch()
{
    search(false);
    std::lock_guard<std::mutex> lock(findings().mutex);
    findings().changed = nullptr;
}

void DlidarSearch::search(bool on)
{
    if (on == on_)
        return;
    if (!on)
    {
        on_ = false;
        DnsServiceBrowseCancel(&findings().browsing);
        return;
    }
    {
        std::lock_guard<std::mutex> lock(findings().mutex);
        findings().by_instance.clear(); // one that was switched off without a goodbye goes
    }
    DNS_SERVICE_BROWSE_REQUEST request{};
    request.Version = DNS_QUERY_REQUEST_VERSION1;
    request.QueryName = service;
    request.pBrowseCallback = browsed;
    on_ = DnsServiceBrowse(&request, &findings().browsing) == DNS_REQUEST_PENDING;
}

std::vector<FoundScanner> DlidarSearch::found() const
{
    std::lock_guard<std::mutex> lock(findings().mutex);
    std::vector<FoundScanner> all;
    for (const auto &[instance, scanner] : findings().by_instance)
        all.push_back(scanner);
    return all;
}
#else
DlidarSearch::DlidarSearch(std::function<void()>) {}
DlidarSearch::~DlidarSearch() = default;
void DlidarSearch::search(bool on) { on_ = on; }
std::vector<FoundScanner> DlidarSearch::found() const { return {}; }
#endif
