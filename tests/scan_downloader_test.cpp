// The Downloader's thread and rules (change scan-downloader, D3 and D5 to D8), with a dLidar in memory: no network and no
// window. The copying itself is tested in scan_copier_test.cpp.

#include "dlidar_search.h"
#include "download_follower.h"
#include "downloader_tab.h"
#include "memory_scanner.h"
#include "gui_view_model.h"
#include "scan_downloader.h"
#include "still_recording.h"

#include <run_reporting.h>

#include <doctest/doctest.h>
#include <laszip/laszip_api.h>

#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <sstream>
#include <thread>

namespace fs = std::filesystem;
using Link = DownloaderState::Link;
using Copying = DownloaderState::Copying;

namespace
{
    struct Quiet : Logger
    {
        void write(LogLevel, std::string_view message) override
        {
            std::lock_guard<std::mutex> lock(mutex);
            text += std::string(message) + "\n";
        }
        std::mutex mutex;
        std::string text;
    };

    struct Passwords : PasswordStore
    {
        std::map<std::string, std::string> kept;
        std::optional<std::string> find(const std::string &host, const std::string &user) const override
        {
            const auto it = kept.find(user + "@" + host);
            return it != kept.end() ? std::optional<std::string>(it->second) : std::nullopt;
        }
        bool save(const std::string &host, const std::string &user, const std::string &password) override
        {
            kept[user + "@" + host] = password;
            return true;
        }
        void forget(const std::string &host, const std::string &user) override { kept.erase(user + "@" + host); }
    };

    // the dLidar of a test: what it holds, whose key it has, which password it takes
    struct Station
    {
        MemoryScanner scanner;
        HostKey key{"ecdsa-sha2-nistp256", "SHA256:first"};
        std::string password = "right";
        std::atomic<int> logins{0};
        std::vector<std::string> given; // the passwords it was sent
        std::function<void()> before_answer; // when it is reached
    };

    class StationLogin : public RemoteLogin
    {
    public:
        explicit StationLogin(Station &station) : station_(station) {}
        const HostKey &host_key() const override { return station_.key; }
        std::string methods() const override { return "in memory"; }
        void login(const std::string &, const std::string &password) override
        {
            station_.given.push_back(password);
            if (password != station_.password)
                throw RemoteError(RemoteError::Kind::Refused, "User name or password is wrong.");
            station_.logins++;
        }
        std::vector<RemoteEntry> list(const std::string &folder) override { return station_.scanner.list(folder); }
        std::unique_ptr<RemoteReader> open(const std::string &path, std::uint64_t offset) override { return station_.scanner.open(path, offset); }

    private:
        Station &station_;
    };

    // a small LAZ with an end, as a scan's
    std::string laz_bytes(const fs::path &folder)
    {
        const fs::path file = folder / "made.laz";
        laszip_POINTER writer = nullptr;
        laszip_create(&writer);
        laszip_header *header = nullptr;
        laszip_get_header_pointer(writer, &header);
        header->version_major = 1;
        header->version_minor = 2;
        header->header_size = 227;
        header->offset_to_point_data = 227;
        header->point_data_format = 1;
        header->point_data_record_length = 28;
        header->number_of_point_records = 2000;
        header->x_scale_factor = header->y_scale_factor = header->z_scale_factor = 0.001;
        laszip_open_writer(writer, file.string().c_str(), 1);
        laszip_point *point = nullptr;
        laszip_get_point_pointer(writer, &point);
        for (int k = 0; k < 2000; k++)
        {
            point->X = k * 7;
            point->Y = k * k % 1000;
            laszip_write_point(writer);
        }
        laszip_close_writer(writer);
        laszip_destroy(writer);
        std::ifstream in(file, std::ios::binary);
        std::stringstream bytes;
        bytes << in.rdbuf();
        return bytes.str();
    }

    // a dLidar that answers its first caller only when let go (or after 5 s, so that a test can't hang)
    struct SlowAnswer
    {
        std::atomic<bool> asked{false}, let_go{false};
        static bool until(const std::atomic<bool> &flag)
        {
            for (int k = 0; k < 500 && !flag; k++)
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            return flag;
        }
        void operator()()
        {
            if (!asked.exchange(true))
                until(let_go);
        }
    };

    struct Desk
    {
        fs::path folder = fs::temp_directory_path() / "lidar_odometry_tests_scan_downloader";
        fs::path destination = folder / "scans";
        Station station;
        Quiet log;
        std::shared_ptr<Passwords> passwords = std::make_shared<Passwords>();
        std::unique_ptr<ScanDownloader> downloader;

        Desk()
        {
            fs::remove_all(folder);
            fs::create_directories(folder);
            const std::string laz = laz_bytes(folder);
            for (int k = 1; k <= 3; k++)
                add_scan("scan-" + std::to_string(k), k, laz);
            downloader = std::make_unique<ScanDownloader>(services(), log, [] {});
            downloader->set_destination(destination.string());
        }
        ~Desk()
        {
            downloader.reset();
            std::error_code none;
            fs::remove_all(folder, none);
        }
        void add_scan(const std::string &name, int k, const std::string &laz)
        {
            const std::string began = "{\"epoch_offset_ns\": " + std::to_string(1000 + k) + "}";
            station.scanner.scans[name] = {k, {{"lidar0001.laz", laz}, {"imu0001.csv", "t,x\n1,2\n"}, {"timing0001.json", began}}};
        }
        ScanDownloader::Services services()
        {
            return {[this](const std::string &) {
                        if (station.before_answer)
                            station.before_answer();
                        return std::make_unique<StationLogin>(station);
                    },
                    passwords, 0.0, 0.0};
        }
        void connect(const std::string &password = "right", std::optional<HostKey> known = std::nullopt)
        {
            downloader->connect({"dlidar", "pi", password, known});
            downloader->wait();
        }
        std::size_t row(const std::string &name) const
        {
            const auto rows = downloader->state().rows;
            for (std::size_t k = 0; k < rows.size(); k++)
                if (rows[k].scan.name == name)
                    return k;
            FAIL("no such scan");
            return 0;
        }
        bool until(const std::function<bool(const DownloaderState &)> &reached) const
        {
            for (int k = 0; k < 500; k++, std::this_thread::sleep_for(std::chrono::milliseconds(10)))
                if (reached(downloader->state()))
                    return true;
            return false;
        }
    };
}

TEST_CASE("scan downloader: connecting lists the scans, newest first, and the password is only in the store")
{
    Desk desk;
    desk.connect();
    const DownloaderState state = desk.downloader->state();
    CHECK(state.link == Link::Connected);
    REQUIRE(state.rows.size() == 3);
    CHECK(state.rows[0].scan.name == "scan-3");
    CHECK(desk.passwords->kept.at("pi@dlidar") == "right");
    CHECK(desk.log.text.find("right") == std::string::npos);
    desk.downloader->disconnect();
    desk.downloader->wait();
    desk.connect("", desk.station.key); // the stored one
    CHECK(desk.downloader->state().link == Link::Connected);
    desk.downloader->forget_password("dlidar", "pi");
    CHECK_FALSE(desk.downloader->password_stored("dlidar", "pi"));
}

TEST_CASE("scan downloader: a wrong password is said and not stored")
{
    Desk desk;
    desk.connect("wrong");
    CHECK(desk.downloader->state().link == Link::Off);
    CHECK_FALSE(desk.downloader->state().error.empty());
    CHECK(desk.passwords->kept.empty());
}

TEST_CASE("scan downloader: the stored password is not sent to a dLidar whose key is not known here")
{
    Desk desk;
    desk.passwords->kept["pi@dlidar"] = "right";
    desk.connect("");
    CHECK(desk.downloader->state().link == Link::Off);
    CHECK_FALSE(desk.downloader->state().error.empty());
    CHECK(desk.station.given.empty());
    desk.connect("", desk.station.key);
    CHECK(desk.downloader->state().link == Link::Connected);
    CHECK(desk.station.given.size() == 1);
}

TEST_CASE("scan downloader: another key than the known one gets no password until it is accepted")
{
    Desk desk;
    desk.connect("right", HostKey{"ecdsa-sha2-nistp256", "SHA256:before"});
    CHECK(desk.downloader->state().link == Link::OtherKey);
    CHECK(desk.station.given.empty());
    desk.downloader->accept_key();
    desk.downloader->wait();
    CHECK(desk.downloader->state().link == Link::Connected);
    CHECK(desk.downloader->state().key == desk.station.key);
}

TEST_CASE("scan downloader: Process ticks Download and locks it")
{
    Desk desk;
    desk.connect();
    ScanDownloader &d = *desk.downloader;
    d.set_process(0, true);
    CHECK(d.state().rows[0].download);
    d.set_download(0, false);
    CHECK(d.state().rows[0].download);
    d.set_process(0, false);
    CHECK(d.state().rows[0].download); // it stays ticked
    d.set_download(0, false);
    CHECK_FALSE(d.state().rows[0].download);
}

TEST_CASE("scan downloader: the ticked scans are copied, those to process are handed over once, in the table's order")
{
    Desk desk;
    desk.connect();
    ScanDownloader &d = *desk.downloader;
    d.set_process(desk.row("scan-1"), true);
    d.set_process(desk.row("scan-3"), true);
    d.start();
    d.wait();
    CHECK(d.state().error == "");
    CHECK(d.take_to_process() == std::vector<fs::path>{desk.destination / "scan-3", desk.destination / "scan-1"});
    CHECK(d.take_to_process().empty());
    CHECK(d.state().rows[desk.row("scan-1")].on_pc);
    CHECK_FALSE(d.state().rows[desk.row("scan-1")].process);
    CHECK_FALSE(fs::exists(desk.destination / "scan-2"));
    // already here: processed from there, with dLidar gone
    d.set_process(desk.row("scan-1"), true);
    const std::size_t opened = desk.station.scanner.opened.size();
    d.start();
    d.wait();
    CHECK(d.take_to_process() == std::vector<fs::path>{desk.destination / "scan-1"});
    CHECK(desk.station.scanner.opened.size() == opened);
}

TEST_CASE("scan downloader: one scan that fails is named, the others go on")
{
    Desk desk;
    desk.connect();
    ScanDownloader &d = *desk.downloader;
    for (std::size_t k = 0; k < 3; k++)
        d.set_process(k, true);
    desk.station.scanner.scans.erase("scan-2"); // deleted on the phone meanwhile
    d.start();
    d.wait();
    CHECK(d.take_to_process().size() == 2);
    CHECK_FALSE(d.state().rows[desk.row("scan-2")].error.empty());
    CHECK(d.state().rows[desk.row("scan-1")].error.empty());
}

TEST_CASE("scan downloader: a lost connection processes nothing; Start connects again and goes on")
{
    Desk desk;
    desk.connect();
    ScanDownloader &d = *desk.downloader;
    d.set_process(desk.row("scan-1"), true);
    int reads = 0;
    desk.station.scanner.before_read = [&] {
        if (++reads == 3)
            throw RemoteError(RemoteError::Kind::Lost, "The connection to dLidar was lost.");
    };
    d.start();
    d.wait();
    CHECK(d.state().link == Link::Lost);
    CHECK(d.state().copying == Copying::No);
    CHECK(d.take_to_process().empty());
    CHECK(d.state().rows.size() == 3);
    d.start();
    d.wait();
    CHECK(d.state().link == Link::Connected);
    CHECK(d.take_to_process().size() == 1);
    CHECK(desk.station.logins == 2);
}

TEST_CASE("scan downloader: connected again under the name in capitals, the ticks stay; another dLidar has none")
{
    Desk desk;
    ScanDownloader &d = *desk.downloader;
    desk.connect();
    d.set_download(desk.row("scan-2"), true);
    const auto connect_to = [&](const std::string &host) {
        d.connect({host, "pi", "right", std::nullopt});
        d.wait();
    };
    connect_to("DLidar");
    CHECK(d.state().rows[desk.row("scan-2")].download);
    connect_to("another");
    CHECK_FALSE(d.state().rows[desk.row("scan-2")].download);
}

TEST_CASE("scan downloader: a scan copied before the connection was lost is processed after the next Start")
{
    Desk desk;
    desk.connect();
    ScanDownloader &d = *desk.downloader;
    d.set_process(desk.row("scan-3"), true);
    d.set_process(desk.row("scan-1"), true);
    auto &opened = desk.station.scanner.opened;
    opened.clear();
    bool lost = false;
    desk.station.scanner.before_read = [&] {
        if (!lost && opened.back().find("scan-1") != std::string::npos)
        {
            lost = true;
            throw RemoteError(RemoteError::Kind::Lost, "The connection to dLidar was lost.");
        }
    };
    d.start();
    d.wait();
    REQUIRE(lost);
    CHECK(d.take_to_process().empty());
    CHECK(d.state().rows[desk.row("scan-3")].on_pc);
    CHECK(d.state().rows[desk.row("scan-3")].process);
    opened.clear();
    d.start();
    d.wait();
    CHECK(d.take_to_process() == std::vector<fs::path>{desk.destination / "scan-3", desk.destination / "scan-1"});
    for (const std::string &file : opened)
        CHECK(file.find("scan-3") == std::string::npos); // not copied again
    for (const DownloadRow &row : d.state().rows)
        CHECK_FALSE((row.download || row.process));
}

TEST_CASE("scan downloader: disconnected while it connects, a new connection is not disturbed by the old one")
{
    Desk desk;
    ScanDownloader &d = *desk.downloader;
    SlowAnswer slow;
    desk.station.before_answer = [&] { slow(); };
    d.connect({"dlidar", "pi", "wrong", std::nullopt});
    REQUIRE(SlowAnswer::until(slow.asked));
    d.disconnect();
    CHECK(d.state().link == Link::Off);
    d.connect({"dlidar", "pi", "right", std::nullopt});
    slow.let_go = true;
    d.wait();
    CHECK(d.state().link == Link::Connected);
    CHECK(d.state().error.empty());
    CHECK(desk.station.given == std::vector<std::string>{"right"}); // the old password was not sent any more
}

TEST_CASE("scan downloader: disconnected while the copying waits, it is off and does not copy")
{
    Desk desk;
    desk.connect();
    ScanDownloader &d = *desk.downloader;
    d.hold();
    d.set_process(0, true);
    d.start();
    CHECK(desk.until([](const DownloaderState &s) { return s.copying == Copying::ScanIsProcessed; }));
    d.disconnect();
    d.wait();
    CHECK(d.state().link == Link::Off);
    CHECK(d.state().copying == Copying::No);
    CHECK(d.take_to_process().empty());
}

TEST_CASE("scan downloader: listed again twice while the connection is lost, the second listing does nothing")
{
    Desk desk;
    desk.connect();
    ScanDownloader &d = *desk.downloader;
    SlowAnswer slow;
    desk.station.scanner.before_list = [&] {
        slow();
        throw RemoteError(RemoteError::Kind::Lost, "The connection to dLidar was lost.");
    };
    d.list_again();
    REQUIRE(SlowAnswer::until(slow.asked));
    d.list_again();
    slow.let_go = true;
    d.wait();
    CHECK(d.state().link == Link::Lost);
    CHECK(d.state().rows.size() == 3);
}

TEST_CASE("scan downloader: while a scan is processed the copying waits; stopped, nothing is processed")
{
    Desk desk;
    desk.connect();
    ScanDownloader &d = *desk.downloader;
    d.hold();
    d.set_process(0, true);
    d.start();
    CHECK(desk.until([](const DownloaderState &s) { return s.copying == Copying::ScanIsProcessed; }));
    CHECK_FALSE(d.working());
    CHECK_FALSE(fs::exists(desk.destination / "scan-3"));
    d.release();
    d.wait();
    CHECK(d.take_to_process().size() == 1);

    d.hold();
    d.set_process(desk.row("scan-1"), true);
    d.start();
    CHECK(desk.until([](const DownloaderState &s) { return s.copying == Copying::ScanIsProcessed; }));
    d.stop();
    d.wait();
    CHECK(d.state().copying == Copying::No);
    CHECK(d.take_to_process().empty());
}

TEST_CASE("scan downloader: Start says what is missing")
{
    DownloaderState state;
    CHECK(start_blocked(state) == "Connect to dLidar first");
    state.link = Link::Connected;
    state.rows.resize(1);
    CHECK(start_blocked(state) == "Tick a scan first");
    state.rows[0].download = true;
    CHECK(start_blocked(state) == "Choose a destination folder first");
    state.destination = "C:/scans";
    CHECK(start_blocked(state).empty());
}

TEST_CASE("dlidar search: the announced folder is used only below the login's home, and the name without the service")
{
    CHECK(folder_announced("PointCloudDump") == "PointCloudDump");
    CHECK(folder_announced("data/scans") == "data/scans");
    for (const char *path : {"", "/etc", "..", "../other", "scans/../../etc", "scans/..", "~root", "a\\b"})
        CHECK(folder_announced(path) == "PointCloudDump");
    CHECK(station_name("Cave one._dlidar._tcp.local") == "Cave one");
}

TEST_CASE("dlidar search: another version of the rules than 1 needs a newer dMapper; none announced does not")
{
    CHECK_FALSE(newer_rules("1"));
    CHECK_FALSE(newer_rules(""));
    CHECK(newer_rules("2"));
    CHECK(newer_rules("10"));
}

TEST_CASE("downloader tab: a known key is kept per host, and replaced when another one was accepted")
{
    const HostKey first{"ecdsa-sha2-nistp256", "SHA256:a/b+c="}, second{"rsa-sha2-512", "SHA256:d"};
    CHECK_FALSE(known_key("", "one"));
    std::string keys = with_known_key("", "one", first);
    keys = with_known_key(keys, "two", second);
    CHECK(known_key(keys, "one") == first);
    CHECK(known_key(keys, "two") == second);
    keys = with_known_key(keys, "one", second);
    CHECK(known_key(keys, "one") == second);
    CHECK(known_key(keys, "two") == second);
    CHECK(with_known_key(keys, "one", second).size() == keys.size());
}

TEST_CASE("downloader tab: a host written in capitals or with a dot at its end is the same dLidar")
{
    const HostKey first{"ecdsa-sha2-nistp256", "SHA256:first"}, second{"rsa-sha2-512", "SHA256:d"};
    const std::string keys = with_known_key("", "one.local", first);
    CHECK(known_key(keys, "ONE.local") == first);
    CHECK(known_key(keys, "One.local.") == first);
    CHECK_FALSE(known_key(keys, "one"));
    CHECK(known_key(with_known_key(keys, "ONE.local", second), "one.local") == second);

    Desk desk;
    DownloaderSettings settings;
    settings.user = "pi";
    settings.host = "DLidar";
    settings.known_keys = with_known_key("", "dlidar", second);
    DownloaderTab tab(*desk.downloader, settings, [] {});
    tab.form().password = "right";
    tab.act({.connect = true});
    desk.downloader->wait();
    tab.update(true, false);
    CHECK(tab.view().state.link == Link::OtherKey); // said, as for the name first typed
    CHECK(desk.station.given.empty());
}

TEST_CASE("scan downloader: it copies, for keeping the PC awake, also while dLidar records, not while a scan is processed")
{
    Desk desk;
    ScanDownloader &d = *desk.downloader;
    desk.connect();
    CHECK_FALSE(d.copying());
    std::atomic<bool> copied{false};
    desk.station.scanner.before_read = [&] { copied = d.copying(); };
    d.set_download(0, true);
    d.start();
    d.wait();
    CHECK(copied);
    CHECK_FALSE(d.copying());
    d.hold();
    d.set_download(1, true);
    d.start();
    CHECK(desk.until([](const DownloaderState &s) { return s.copying == Copying::ScanIsProcessed; }));
    CHECK_FALSE(d.copying());
    d.release();
    d.wait();
}

TEST_CASE("downloader tab: what is needed to connect again is in the settings, the password is not; a closed tab ends the connection")
{
    Desk desk;
    DownloaderSettings settings;
    settings.destination = desk.destination.string();
    DownloaderTab tab(*desk.downloader, settings, [] {});
    tab.form().host = "dlidar";
    tab.form().user = "pi";
    tab.form().password = "right";
    tab.act({.connect = true});
    CHECK(tab.form().password.empty());
    desk.downloader->wait();
    tab.update(true, false);
    CHECK(settings.host == "dlidar");
    CHECK(settings.user == "pi");
    CHECK(known_key(settings.known_keys, "dlidar") == desk.station.key);
    CHECK(tab.holds() == "dlidar");
    tab.update(false, false);
    desk.downloader->wait();
    tab.update(false, false);
    CHECK(tab.holds().empty());
    tab.update(true, false);
    CHECK(tab.view().password_stored);
    tab.act({.forget_password = true});
    tab.update(true, false);
    CHECK_FALSE(tab.view().password_stored);
}

TEST_CASE("downloader tab: a click on a dLidar found connects with the stored password, and without one only fills in its host")
{
    Desk desk;
    DownloaderSettings settings;
    settings.user = "pi";
    DownloaderTab tab(*desk.downloader, settings, [] {});
    const FoundScanner found{"Station one", "dlidar", "PointCloudDump"};
    const auto click = [&](const FoundScanner &one) {
        tab.act({.pick = one});
        desk.downloader->wait();
        tab.update(true, false);
        return tab.view().state.link;
    };
    CHECK(click(found) == Link::Off); // nothing stored yet
    CHECK(tab.form().host == "dlidar");
    CHECK(desk.station.given.empty());
    tab.form().password = "right";
    tab.act({.connect = true});
    desk.downloader->wait();
    const auto disconnect = [&] {
        tab.act({.disconnect = true});
        desk.downloader->wait();
        tab.update(true, false);
    };
    tab.update(true, false);
    disconnect();
    tab.form().host = "another";
    CHECK(click(found) == Link::Connected);
    CHECK(tab.holds() == "dlidar");
    CHECK(desk.station.given.size() == 2);
    disconnect();
    FoundScanner newer = found;
    newer.newer = true;
    CHECK(click(newer) == Link::Off); // dMapper has to be updated first
    desk.station.key.fingerprint = "SHA256:other"; // another device under the same name
    CHECK(click(found) == Link::OtherKey);
    CHECK(desk.station.given.size() == 2); // no password was sent to it
}

TEST_CASE("downloader tab: a click on a dLidar sends neither a password typed for another one nor a stored one without its key")
{
    Desk desk;
    desk.passwords->kept["pi@dlidar"] = "right";
    DownloaderSettings settings;
    settings.user = "pi";
    DownloaderTab tab(*desk.downloader, settings, [] {});
    const auto click = [&] {
        tab.form().host = "another";
        tab.form().password = "of another";
        tab.act({.pick = FoundScanner{"Station one", "dlidar", "PointCloudDump"}});
        desk.downloader->wait();
        CHECK(tab.form().password.empty());
    };
    click(); // its key is not known
    CHECK_FALSE(tab.view().password_stored);
    CHECK(desk.station.given.empty());
    settings.known_keys = with_known_key("", "dlidar", desk.station.key);
    tab.form().host = "another";
    tab.update(true, false);
    click();
    CHECK(desk.station.given == std::vector<std::string>{"right"});
}

TEST_CASE("downloader tab: closed while it connects, the settings keep the host and the user")
{
    Desk desk;
    SlowAnswer slow;
    desk.station.before_answer = [&] { slow(); };
    DownloaderSettings settings;
    settings.host = "dlidar";
    settings.user = "pi";
    DownloaderTab tab(*desk.downloader, settings, [] {});
    tab.form().password = "right";
    tab.act({.connect = true});
    REQUIRE(SlowAnswer::until(slow.asked));
    tab.update(false, false);
    slow.let_go = true;
    desk.downloader->wait();
    tab.update(false, false);
    CHECK(tab.view().state.link == Link::Off);
    CHECK(settings.host == "dlidar");
    CHECK(settings.user == "pi");
    CHECK(settings.known_keys.empty());
    CHECK(desk.station.given.empty());
}

TEST_CASE("downloader tab: spaces around the host are taken off, so that its key is known the next time")
{
    Desk desk;
    DownloaderSettings settings;
    DownloaderTab tab(*desk.downloader, settings, [] {});
    tab.form().host = " dlidar ";
    tab.form().user = "pi";
    tab.form().password = "right";
    tab.act({.connect = true});
    desk.downloader->wait();
    tab.update(true, false);
    CHECK(tab.form().host == "dlidar");
    CHECK(settings.host == "dlidar");
    CHECK(known_key(settings.known_keys, "dlidar") == desk.station.key);
    desk.station.key.fingerprint = "SHA256:other"; // another device under the same name
    tab.form().host = "dlidar ";
    tab.form().password = "right";
    tab.act({.connect = true});
    desk.downloader->wait();
    CHECK(desk.downloader->state().link == Link::OtherKey);
    CHECK(desk.station.given.size() == 1);
}

TEST_CASE("downloads to process: each gets a Processing tab behind, the first one runs and the next waits")
{
    Desk desk;
    GuiViewModel model([] {}, desk.services());
    RunView view;
    TabBook tabs;
    RunFollower runs(model, view, tabs, "Results");
    DownloadFollower follower(model, runs, tabs, "Processing");
    const std::uint64_t front = tabs.front().id;
    model.downloader().set_destination(desk.destination.string());
    model.downloader().connect({"dlidar", "pi", "right", std::nullopt});
    model.downloader().wait();
    model.downloader().set_process(0, true);
    model.downloader().set_process(2, true);
    CHECK_FALSE(follower.update());
    model.downloader().start();
    model.downloader().wait();
    CHECK(follower.update());
    REQUIRE(tabs.tabs().size() == 3);
    CHECK(tabs.front().id == front);
    CHECK(tabs.tabs()[1].title == "Processing-scan-3");
    CHECK(tabs.tabs()[2].title == "Processing-scan-1");
    CHECK(model.run_tab() == tabs.tabs()[1].id);
    CHECK(model.status_of(tabs.tabs()[2].id).state == RunState::Queued);
    CHECK_FALSE(follower.update());
    model.wait_for_run(); // the made-up scan can't be loaded
}

namespace
{
    // dLidar records a scan: its file grows with every look, until it is saved
    struct Recording
    {
        std::atomic<bool> records{false}, saved{false};
        explicit Recording(Station &station)
        {
            station.scanner.before_list = [this, &station] {
                if (!records)
                    return;
                auto &scan = station.scanner.scans["scan-9"];
                scan.modified_s = 9;
                if (saved)
                    scan.files = {{"lidar0001.laz", "saved"}};
                else
                    scan.files["points_temp0001.bin"] += "more";
            };
        }
    };
}

TEST_CASE("scan downloader: while dLidar records nothing is copied; it goes on once the scan is saved")
{
    Desk desk;
    desk.connect();
    ScanDownloader &d = *desk.downloader;
    Recording recording(desk.station);
    recording.records = true;
    d.set_download(desk.row("scan-1"), true);
    d.start();
    CHECK(desk.until([](const DownloaderState &s) { return s.copying == Copying::DlidarRecords; }));
    CHECK_FALSE(fs::exists(desk.destination / "scan-1.part"));
    CHECK_FALSE(fs::exists(desk.destination / "scan-1"));
    recording.saved = true;
    d.wait();
    CHECK(d.state().copying == Copying::No);
    CHECK(fs::exists(desk.destination / "scan-1" / "lidar0001.laz"));
}

TEST_CASE("scan downloader: a recording that begins during a copy holds the copy, which goes on afterwards")
{
    Desk desk;
    desk.connect();
    ScanDownloader &d = *desk.downloader;
    Recording recording(desk.station);
    desk.station.scanner.before_read = [&] { recording.records = true; };
    d.set_download(desk.row("scan-1"), true);
    d.start();
    CHECK(desk.until([](const DownloaderState &s) { return s.copying == Copying::DlidarRecords; }));
    CHECK_FALSE(fs::exists(desk.destination / "scan-1"));
    recording.saved = true;
    d.wait();
    CHECK(fs::exists(desk.destination / "scan-1" / "lidar0001.laz"));
}

TEST_CASE("gui view-model: a run holds the copying, the export and the merge, and so does a paused one that goes on")
{
    Desk desk;
    const fs::path recording = desk.folder / "recording";
    fs::create_directories(recording);
    REQUIRE(write_still_recording(recording));
    GuiViewModel model([] {}, desk.services());
    ScanDownloader &d = model.downloader();
    d.set_destination(desk.destination.string());
    d.connect({"dlidar", "pi", "right", std::nullopt});
    d.wait();
    REQUIRE(d.state().rows.size() == 3);
    const auto ask_all = [&](std::size_t row) {
        d.set_download(row, true);
        d.start();
        model.merger().fit({desk.folder / "none", desk.folder / "none either", {}});
        model.exporter().start({desk.folder / "none", "a place", {{0.0, 1.0}}, std::nullopt, desk.folder / "place.laz"});
    };
    const auto all_wait = [&] {
        for (int k = 0; k < 500 && d.state().copying != Copying::ScanIsProcessed; k++)
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        return d.state().copying == Copying::ScanIsProcessed && model.merger().state().waits && model.exporter().progress().held == 1;
    };
    const auto all_done = [&] {
        d.wait();
        model.merger().wait();
        model.exporter().wait();
        return d.state().copying == Copying::No && !model.merger().state().waits && model.exporter().progress().held == 0;
    };

    REQUIRE(model.pick_recording(recording.string()));
    REQUIRE(model.start_run());
    model.pause_run();
    ask_all(0);
    CHECK(all_wait());
    for (int k = 0; k < 3000 && !model.may_read(); k++)
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    REQUIRE(model.may_read()); // the run has come to its checkpoint
    model.open_next_result();  // as every frame
    CHECK(all_done());

    model.resume_run();
    ask_all(1);
    CHECK(all_wait());
    model.continue_run();
    model.wait_for_run();
    CHECK(model.status().state == RunState::Finished);
    CHECK(all_wait()); // until the next frame
    model.open_next_result();
    CHECK(all_done());
}
