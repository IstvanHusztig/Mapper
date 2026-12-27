#pragma once

// Fetches scans from a dLidar on a thread of its own (change scan-downloader, D3 and D5 to D8): connects, lists the scans,
// and copies the chosen ones one after the other. While a scan is processed, or dLidar records one, the copying waits.
// Without ImGui, GLFW or OpenGL. Tests: tests/scan_downloader_test.cpp.

#include <remote_login.h>
#include <remote_scans.h>

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

class Logger;

// the folder of the scans under the login's home, unless the network says another one
inline constexpr const char *dlidar_scan_folder = "PointCloudDump";

struct DownloadRow
{
    RemoteScan scan;
    bool download = false, process = false;     // as ticked; process ticks download too
    std::optional<std::filesystem::path> on_pc; // its whole copy in the destination
    std::string error;                          // why its last copy failed
};

struct DownloaderState
{
    enum class Link
    {
        Off,
        Connecting,
        OtherKey, // another key than the known one answered: no password was sent, the user decides
        Connected,
        Lost // the table stays; Start or Connect goes on
    };
    enum class Copying
    {
        No,
        Goes,
        DlidarRecords,  // waits
        ScanIsProcessed // waits
    };
    Link link = Link::Off;
    std::string host, user;
    HostKey key;       // of the one that answered
    std::string error; // why the last thing asked failed
    std::vector<DownloadRow> rows;
    std::string destination;
    Copying copying = Copying::No;
    std::string scan;                 // the one being copied
    std::size_t number = 0, of = 0;   // its place among the chosen ones
    std::uint64_t bytes = 0, all = 0; // of all chosen ones
    double bytes_per_s = 0.0;         // 0: not known yet
};

// why Start can't be pressed now; empty: it can
std::string start_blocked(const DownloaderState &state);

class ScanDownloader
{
public:
    struct Services
    {
        // reaches a host; throws RemoteError
        std::function<std::unique_ptr<RemoteLogin>(const std::string &host)> connect;
        std::shared_ptr<PasswordStore> passwords;
        // between the two looks that tell whether dLidar records, and from then on
        double first_look_s = 3.0, look_again_s = 10.0;
    };
    // changed: called on the downloader's thread when its state has changed
    ScanDownloader(Services services, Logger &log, std::function<void()> changed);
    ~ScanDownloader() { close(); }
    ScanDownloader(const ScanDownloader &) = delete;
    ScanDownloader &operator=(const ScanDownloader &) = delete;

    struct Login
    {
        std::string host, user;
        std::string password;             // empty: the stored one, only for a dLidar whose key is known
        std::optional<HostKey> known_key; // none: a dLidar never seen before
        std::string folder = dlidar_scan_folder;
    };
    // logs in, stores the password and lists the scans
    void connect(const Login &login);
    // the other key is dLidar's from now on (a newly written card): logs in
    void accept_key();
    void disconnect();
    void list_again();
    bool password_stored(const std::string &host, const std::string &user) const;
    void forget_password(const std::string &host, const std::string &user);

    // nothing while the scans are copied
    void set_download(std::size_t row, bool on);
    void set_process(std::size_t row, bool on);
    void set_destination(const std::string &folder);
    // copies the scans ticked; nothing if start_blocked
    void start();
    // what is copied so far stays, and the next Start goes on with it
    void stop();
    // Once, after all chosen scans have been copied or have failed: the folders to process, in the table's order. Nothing
    // after a stop or a lost connection.
    std::vector<std::filesystem::path> take_to_process();

    // A scan is processed from now on, or not any more: the copying waits meanwhile. Doesn't wait itself.
    void hold();
    void release();
    // it still reads or writes a part, although held
    bool working() const;
    // it copies, or goes on by itself once dLidar has recorded; not while a scan is processed
    bool copying() const;
    // the window closes: stopped and waited for
    void close();

    DownloaderState state() const;
    // waits until what was asked is done (tests)
    void wait();

private:
    enum class Ask
    {
        Connect,
        Disconnect,
        List,
        LookAtDestination,
        Copy
    };
    struct Stopped
    {
    };
    struct Job; // the copying going on

    void ask(Ask what);
    void work();
    void perform(Ask what);
    void failed(const RemoteError &error);
    // false: another key answered
    bool log_in();
    void list();
    void look_at_destination();
    void copy_chosen();
    std::string scan_folder() const;
    std::vector<DownloadRow> chosen() const;
    std::optional<std::filesystem::path> copy_one(Job &job, const DownloadRow &row);
    void copied_so_far(Job &job, std::uint64_t bytes);
    void wait_for_quiet(Job &job, bool first);
    // waits while held; throws Stopped
    void pause_point();
    void sleep(double seconds);
    // with mutex_ held: no connect or disconnect came since the thread began what it does; otherwise its outcome is ignored
    bool wanted() const { return doing_ == session_; }
    // throws Stopped
    void stop_if_unwanted() const;
    void set_copying(DownloaderState::Copying copying);
    // nothing when it is not wanted any more
    void change(const std::function<void(DownloaderState &)> &change);

    const Services services_;
    Logger &log_;
    std::function<void()> changed_;
    std::unique_ptr<RemoteLogin> remote_; // the thread's

    mutable std::mutex mutex_; // of what follows
    std::condition_variable wake_;
    DownloaderState state_;
    Login login_; // its password only until it is stored
    std::deque<Ask> asked_;
    std::vector<std::filesystem::path> to_process_;
    std::uint64_t session_ = 0; // one more with each connect and disconnect
    std::uint64_t doing_ = 0;   // the session of what the thread does
    bool busy_ = false;    // something asked is being done
    bool copies_ = false;  // that is the copying, and it is not waiting
    bool stop_ = false, held_ = false, closing_ = false;
    std::thread worker_; // the main thread's
};

// a real dLidar over SFTP, and Windows' password store
ScanDownloader::Services dlidar_services();
