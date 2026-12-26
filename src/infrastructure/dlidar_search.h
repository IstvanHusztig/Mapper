#pragma once

// Finds the dLidars that announce themselves in the network (change scan-downloader, D4), with Windows' own functions:
// the service _dlidar._tcp, its name, and the texts "path" (the folder of the scans) and "v" (the version of the rules by
// which they are fetched). Nothing is sent to them.

#include <functional>
#include <string>
#include <vector>

struct FoundScanner
{
    std::string name;   // as announced: the station's name
    std::string host;   // its host name in the network, else its address
    std::string folder; // of its scans, under the login's home
    bool newer = false; // its scans are fetched by rules this dMapper does not know: dMapper has to be updated
    bool operator==(const FoundScanner &) const = default;
};

// the announced folder if it is one below the login's home, else dLidar's usual one
std::string folder_announced(const std::string &path);
// whether the announced version of the rules is another than the one dMapper knows; none announced counts as known
bool newer_rules(const std::string &version);
// the station's name out of "<name>._dlidar._tcp.local"
std::string station_name(const std::string &instance);

// one search at a time in the program
class DlidarSearch
{
public:
    // changed: called on a thread of Windows' when one was found or has gone
    explicit DlidarSearch(std::function<void()> changed);
    ~DlidarSearch();
    DlidarSearch(const DlidarSearch &) = delete;
    DlidarSearch &operator=(const DlidarSearch &) = delete;

    // searches from now on, or not any more; nothing if it does already
    void search(bool on);
    std::vector<FoundScanner> found() const;

private:
    bool on_ = false;
};
