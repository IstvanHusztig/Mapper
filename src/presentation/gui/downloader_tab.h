#pragma once

// What the Downloader's tab holds and does (change scan-downloader, D3, D4, D9): the login typed in, the dLidars found in
// the network, the keys known, and the actions its panel asks for. No ImGui. Tests: tests/scan_downloader_test.cpp.

#include "app_settings.h"
#include "scan_downloader.h"

#include <dlidar_search.h>

#include <functional>
#include <optional>
#include <string>
#include <vector>

// what the user types; the password is wiped as soon as it is handed over
struct DownloaderForm
{
    std::string host, user, password;
    std::string destination;
};

// what the panel shows
struct DownloaderView
{
    DownloaderState state;
    std::vector<FoundScanner> found;
    bool password_stored = false; // and the dLidar is known, so that it can be used
};

struct ScanTick
{
    std::size_t row = 0;
    bool on = false;
};
// what the panel was asked for in a frame
struct DownloadRequest
{
    bool connect = false, accept_key = false, disconnect = false, list_again = false, forget_password = false;
    std::optional<FoundScanner> pick; // one of the dLidars found was clicked
    std::optional<ScanTick> download, process;
    bool pick_destination = false;
    bool start = false, stop = false;
};

// the known keys as the app settings keep them: "<host> <type> <fingerprint>" each, with ";" between them
std::optional<HostKey> known_key(const std::string &known_keys, const std::string &host);
std::string with_known_key(const std::string &known_keys, const std::string &host, const HostKey &key);

class DownloaderTab
{
public:
    // changed: called on another thread when a dLidar was found or has gone
    DownloaderTab(ScanDownloader &downloader, DownloaderSettings &settings, std::function<void()> changed);

    DownloaderForm &form() { return form_; }
    const DownloaderView &view() const { return view_; }
    // the dLidar the tab is about, for its name; empty while there is none
    std::string holds() const;
    // Once a frame. open: there is a Downloader tab (closed, the connection ends); in_front: it is the one shown (the
    // network is searched only then, until connected).
    void update(bool open, bool in_front);
    // the actions but pick_destination, which needs a file dialog
    void act(const DownloadRequest &request);

private:
    void connect();
    // fills in its host, and connects if the password is stored
    void pick(const FoundScanner &found);
    void look_for_password();

    ScanDownloader &downloader_;
    DownloaderSettings &settings_;
    DlidarSearch search_;
    DownloaderForm form_;
    DownloaderView view_;
    std::string password_of_; // the login view_.password_stored is about
};
