#include "scan_downloader.h"

#include <run_reporting.h>
#include <sftp_scanner.h>
#include <windows_password_store.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <utility>

namespace fs = std::filesystem;

namespace
{
    using Link = DownloaderState::Link;
    using Copying = DownloaderState::Copying;

    double now_s()
    {
        return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    }

    struct WipedAtTheEnd
    {
        std::string &secret;
        ~WipedAtTheEnd() { wipe(secret); }
    };

    // Only for a dLidar known here: without its key nothing says who would get the password. Windows finds "ONE.local" for
    // "one.local", and it can have a password whose key was not kept (the connection lost right after the login).
    void use_stored_password(ScanDownloader::Login &login, const PasswordStore &passwords)
    {
        std::optional<std::string> stored = login.known_key ? passwords.find(login.host, login.user) : std::nullopt;
        if (!stored || stored->empty())
            throw RemoteError(RemoteError::Kind::Refused, "Enter the password.");
        login.password = *stored;
        wipe(*stored);
    }

    bool ticked(const DownloadRow &row) { return row.download || row.process; }
    bool same_scan(const RemoteScan &a, const RemoteScan &b)
    {
        return a.began_ns && b.began_ns ? a.began_ns == b.began_ns : a.name == b.name;
    }

    void check_space(std::uint64_t bytes, const fs::path &destination)
    {
        std::error_code error;
        fs::create_directories(destination, error);
        if (error)
            throw CopyError("The destination \"" + destination.string() + "\" can't be made (" + error.message() + ").");
        const fs::space_info space = fs::space(destination, error);
        constexpr double gigabyte = 1e9;
        char text[160];
        std::snprintf(text, sizeof(text), "The destination has %.1f GB free, the chosen scans need %.1f GB.", static_cast<double>(space.available) / gigabyte,
                      static_cast<double>(bytes) / gigabyte);
        if (!error && space.available < bytes)
            throw CopyError(text);
    }
}

std::string start_blocked(const DownloaderState &state)
{
    if (state.link != Link::Connected && state.link != Link::Lost)
        return "Connect to dLidar first";
    if (state.copying != Copying::No)
        return "The scans are being copied";
    if (std::none_of(state.rows.begin(), state.rows.end(), ticked))
        return "Tick a scan first";
    return state.destination.empty() ? "Choose a destination folder first" : "";
}

// the scans chosen, how far they are and how fast it goes
struct ScanDownloader::Job
{
    fs::path destination;
    std::string folder; // on dLidar
    RecordingWatch watch;
    double looked_at = 0.0, told_at = 0.0;
    std::uint64_t before = 0;  // of the scans done
    std::uint64_t to_copy = 0; // of this one, when it began
    std::uint64_t size = 0;    // this one's
    double since = 0.0;        // the speed's last second
    std::uint64_t bytes_then = 0;
    double bytes_per_s = 0.0;

    // the speed over the last seconds; waiting does not count
    void measure(std::uint64_t bytes, double now)
    {
        if (since == 0.0 || bytes < bytes_then)
        {
            since = now;
            bytes_then = bytes;
        }
        if (now - since < 1.0)
            return;
        const double speed = static_cast<double>(bytes - bytes_then) / (now - since);
        bytes_per_s = bytes_per_s == 0.0 ? speed : 0.7 * bytes_per_s + 0.3 * speed;
        since = now;
        bytes_then = bytes;
    }
};

ScanDownloader::ScanDownloader(Services services, Logger &log, std::function<void()> changed)
    : services_(std::move(services)), log_(log), changed_(std::move(changed))
{
}

ScanDownloader::Services dlidar_services()
{
    return {[](const std::string &host) { return std::make_unique<SftpScanner>(host); }, std::make_shared<WindowsPasswordStore>()};
}

// ---- asked by the window ----

void ScanDownloader::connect(const Login &login)
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (state_.copying != Copying::No || state_.link == Link::Connecting)
            return;
        if (!same_host(state_.host, login.host)) // another dLidar: its scans are not in the table
            state_.rows.clear();
        session_++;
        wipe(login_.password);
        login_ = login;
        state_.host = login.host;
        state_.user = login.user;
        state_.link = Link::Connecting;
        state_.error.clear();
    }
    ask(Ask::Connect);
}

void ScanDownloader::accept_key()
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (state_.link != Link::OtherKey)
            return;
        login_.known_key = state_.key;
        state_.link = Link::Connecting;
    }
    ask(Ask::Connect);
}

void ScanDownloader::disconnect()
{
    stop();
    {
        std::lock_guard<std::mutex> lock(mutex_);
        session_++;
        asked_.clear();
        wipe(login_.password);
        const std::string destination = state_.destination;
        state_ = DownloaderState();
        state_.destination = destination;
        to_process_.clear();
    }
    ask(Ask::Disconnect);
}

void ScanDownloader::list_again()
{
    if (state().link == Link::Connected)
        ask(Ask::List);
}

bool ScanDownloader::password_stored(const std::string &host, const std::string &user) const
{
    std::optional<std::string> password = services_.passwords->find(host, user);
    if (password)
        wipe(*password);
    return password.has_value();
}

void ScanDownloader::forget_password(const std::string &host, const std::string &user)
{
    services_.passwords->forget(host, user);
}

void ScanDownloader::set_download(std::size_t row, bool on)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (row < state_.rows.size() && state_.copying == Copying::No && state_.rows[row].scan.can_be_fetched() && !state_.rows[row].process)
        state_.rows[row].download = on;
}

void ScanDownloader::set_process(std::size_t row, bool on)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (row >= state_.rows.size() || state_.copying != Copying::No || !state_.rows[row].scan.can_be_fetched())
        return;
    state_.rows[row].process = on;
    if (on)
        state_.rows[row].download = true;
}

void ScanDownloader::set_destination(const std::string &folder)
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (state_.destination == folder || state_.copying != Copying::No)
            return;
        state_.destination = folder;
        if (state_.rows.empty())
            return;
    }
    ask(Ask::LookAtDestination);
}

void ScanDownloader::start()
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!start_blocked(state_).empty())
            return;
        state_.copying = Copying::Goes;
        state_.error.clear();
        state_.scan.clear();
        state_.number = state_.of = 0;
        state_.bytes = state_.all = 0;
        state_.bytes_per_s = 0.0;
        for (DownloadRow &row : state_.rows)
            row.error.clear();
    }
    ask(Ask::Copy);
}

void ScanDownloader::stop()
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (state_.copying == Copying::No)
            return;
        stop_ = true;
        if (std::erase(asked_, Ask::Copy) > 0) // not begun yet
            state_.copying = Copying::No;
    }
    wake_.notify_all();
}

std::vector<fs::path> ScanDownloader::take_to_process()
{
    std::lock_guard<std::mutex> lock(mutex_);
    return std::exchange(to_process_, {});
}

void ScanDownloader::hold()
{
    std::lock_guard<std::mutex> lock(mutex_);
    held_ = true;
}

void ScanDownloader::release()
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!held_)
            return;
        held_ = false;
    }
    wake_.notify_all();
}

bool ScanDownloader::working() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return copies_;
}

bool ScanDownloader::copying() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return state_.copying == Copying::Goes || state_.copying == Copying::DlidarRecords;
}

void ScanDownloader::close()
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        closing_ = true;
        wipe(login_.password);
    }
    wake_.notify_all();
    if (worker_.joinable())
        worker_.join();
}

DownloaderState ScanDownloader::state() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return state_;
}

void ScanDownloader::wait()
{
    std::unique_lock<std::mutex> lock(mutex_);
    wake_.wait(lock, [this] { return !busy_ && asked_.empty(); });
}

// ---- its thread ----

void ScanDownloader::ask(Ask what)
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (closing_)
            return;
        asked_.push_back(what);
    }
    if (!worker_.joinable())
        worker_ = std::thread([this] { work(); });
    wake_.notify_all();
}

void ScanDownloader::work()
{
    std::unique_lock<std::mutex> lock(mutex_);
    while (true)
    {
        wake_.wait(lock, [this] { return closing_ || !asked_.empty(); });
        if (closing_)
            break;
        const Ask what = asked_.front();
        asked_.pop_front();
        doing_ = session_;
        busy_ = true;
        stop_ = false;
        copies_ = what == Ask::Copy;
        lock.unlock();
        perform(what);
        lock.lock();
        busy_ = copies_ = false;
        lock.unlock();
        wake_.notify_all();
        changed_();
        lock.lock();
    }
    lock.unlock();
    remote_.reset();
}

void ScanDownloader::perform(Ask what)
{
    try
    {
        switch (what)
        {
        case Ask::Connect:
            if (log_in())
                list();
            break;
        case Ask::Disconnect:
            remote_.reset();
            break;
        case Ask::List:
            if (remote_) // the listing before this one may have lost it
                list();
            break;
        case Ask::LookAtDestination:
            look_at_destination();
            break;
        case Ask::Copy:
            copy_chosen();
            break;
        }
    }
    catch (const Stopped &)
    {
        log_info(log_) << (what == Ask::Copy ? "downloader: stopped; what is copied so far stays" : "downloader: disconnected before it was connected");
    }
    catch (const RemoteError &e)
    {
        failed(e);
    }
    catch (const std::exception &e)
    {
        log_error(log_) << "downloader: " << e.what();
        change([&](DownloaderState &s) { s.error = e.what(); });
    }
    if (what == Ask::Copy)
        set_copying(Copying::No);
}

void ScanDownloader::failed(const RemoteError &error)
{
    log_error(log_) << "downloader: " << error.what();
    const bool gone = error.kind() == RemoteError::Kind::Lost || error.kind() == RemoteError::Kind::NotReached;
    if (gone)
        remote_.reset();
    change([&](DownloaderState &s) {
        s.error = error.what();
        if (!remote_)
            s.link = s.rows.empty() ? Link::Off : Link::Lost;
    });
    std::lock_guard<std::mutex> lock(mutex_);
    // only a connection lost needs it again, for the next Start
    if (wanted() && (error.kind() == RemoteError::Kind::Refused || state_.link == Link::Off))
        wipe(login_.password);
}

bool ScanDownloader::log_in()
{
    remote_.reset();
    Login login;
    const WipedAtTheEnd password{login.password};
    {
        std::lock_guard<std::mutex> lock(mutex_);
        login = login_;
    }
    std::unique_ptr<RemoteLogin> remote = services_.connect(login.host);
    stop_if_unwanted(); // no password is sent then
    const HostKey key = remote->host_key();
    log_info(log_) << "downloader: " << login.host << " answers with the key " << key.type << " " << key.fingerprint << " (" << remote->methods() << ")";
    if (login.known_key && *login.known_key != key)
    {
        log_warning(log_) << "downloader: that is another key than before; no password was sent";
        change([&](DownloaderState &s) {
            s.key = key;
            s.link = Link::OtherKey;
        });
        return false;
    }
    const bool typed = !login.password.empty();
    if (!typed)
        use_stored_password(login, *services_.passwords);
    remote->login(login.user, login.password);
    stop_if_unwanted();
    const bool stored = !typed || services_.passwords->save(login.host, login.user, login.password);
    if (!stored)
        log_warning(log_) << "downloader: Windows did not store the password; it has to be typed again next time";
    remote_ = std::move(remote);
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!wanted()) // login_ is another one by now
            throw Stopped();
        login_.known_key = key;
        if (stored) // a lost connection takes it from there
            wipe(login_.password);
    }
    change([&](DownloaderState &s) {
        s.key = key;
        s.link = Link::Connected;
        s.error.clear();
    });
    return true;
}

void ScanDownloader::list()
{
    const std::string folder = scan_folder();
    std::vector<DownloadRow> rows;
    for (RemoteScan &scan : list_scans(*remote_, folder))
        rows.push_back({std::move(scan), false, false, std::nullopt, ""});
    log_info(log_) << "downloader: " << rows.size() << " scans on dLidar";
    change([&](DownloaderState &s) {
        for (DownloadRow &row : rows) // the ticks stay
            for (const DownloadRow &before : s.rows)
                if (same_scan(row.scan, before.scan) && row.scan.can_be_fetched())
                {
                    row.download = before.download;
                    row.process = before.process;
                }
        s.rows = rows;
    });
    look_at_destination();
}

void ScanDownloader::look_at_destination()
{
    const DownloaderState now = state();
    std::vector<std::optional<fs::path>> there;
    for (const DownloadRow &row : now.rows)
        there.push_back(now.destination.empty() ? std::nullopt : copy_already_there(row.scan, now.destination));
    change([&](DownloaderState &s) {
        for (std::size_t k = 0; k < s.rows.size() && k < there.size(); k++)
            s.rows[k].on_pc = there[k];
    });
}

std::string ScanDownloader::scan_folder() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return login_.folder;
}

std::vector<DownloadRow> ScanDownloader::chosen() const
{
    std::vector<DownloadRow> rows = state().rows;
    std::erase_if(rows, [](const DownloadRow &row) { return !ticked(row); });
    return rows;
}

void ScanDownloader::copy_chosen()
{
    const std::vector<DownloadRow> rows = chosen();
    const std::string folder = scan_folder();
    Job job{state().destination, folder, RecordingWatch(folder)};
    std::uint64_t all = 0, room = 0;
    for (const DownloadRow &row : rows)
    {
        all += bytes_to_copy(row.scan, job.destination, part_read_again, &written_);
        room += room_needed(row.scan, job.destination);
    }
    check_space(room, job.destination);
    change([&](DownloaderState &s) {
        s.all = all;
        s.of = rows.size();
    });
    const bool all_there = std::all_of(rows.begin(), rows.end(), [&](const DownloadRow &row) { return copy_already_there(row.scan, job.destination).has_value(); });
    if (!all_there)
    {
        if (!remote_ && !log_in())
            return;
        wait_for_quiet(job, true);
    }
    std::vector<fs::path> to_process;
    std::vector<RemoteScan> copied;
    for (std::size_t k = 0; k < rows.size(); k++)
    {
        change([&](DownloaderState &s) {
            s.scan = rows[k].scan.name;
            s.number = k + 1;
        });
        const std::optional<fs::path> copy = copy_one(job, rows[k]);
        if (!copy)
            continue;
        copied.push_back(rows[k].scan);
        if (rows[k].process)
            to_process.push_back(*copy);
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (stop_ || !wanted())
        return;
    to_process_ = std::move(to_process);
    // Only now: after a stop or a lost connection all stay ticked, so that the next Start processes those copied before
    // it too. One that failed stays ticked as well.
    for (DownloadRow &row : state_.rows)
        if (std::any_of(copied.begin(), copied.end(), [&](const RemoteScan &scan) { return same_scan(scan, row.scan); }))
            row.download = row.process = false;
}

std::optional<fs::path> ScanDownloader::copy_one(Job &job, const DownloadRow &row)
{
    job.size = row.scan.bytes();
    job.to_copy = bytes_to_copy(row.scan, job.destination, part_read_again, &written_);
    CopyHooks hooks;
    hooks.written = &written_;
    hooks.progress = [&](std::uint64_t bytes) { copied_so_far(job, bytes); };
    hooks.checkpoint = [&] {
        pause_point();
        if (now_s() - job.looked_at >= services_.look_again_s)
            wait_for_quiet(job, false);
    };
    std::optional<fs::path> copy;
    std::string error;
    try
    {
        copy = copy_already_there(row.scan, job.destination); // needs no connection
        if (!copy)
            copy = copy_scan(*remote_, job.folder, row.scan, job.destination, hooks);
        log_info(log_) << "downloader: " << row.scan.name << " is in " << copy->string();
    }
    catch (const CopyError &e)
    {
        error = e.what();
    }
    catch (const RemoteError &e)
    {
        if (e.kind() == RemoteError::Kind::Lost || e.kind() == RemoteError::Kind::NotReached)
            throw;
        error = e.what();
    }
    if (!copy)
        log_error(log_) << "downloader: " << row.scan.name << " was not copied: " << error;
    job.before += job.to_copy;
    change([&](DownloaderState &s) {
        s.bytes = job.before;
        for (DownloadRow &r : s.rows)
            if (same_scan(r.scan, row.scan))
            {
                r.on_pc = copy;
                r.error = error;
            }
    });
    return copy;
}

void ScanDownloader::copied_so_far(Job &job, std::uint64_t bytes)
{
    // what an earlier copy left there is not copied now
    const std::uint64_t there = job.size - job.to_copy;
    const std::uint64_t done = job.before + (bytes > there ? bytes - there : 0);
    const double now = now_s();
    job.measure(done, now);
    if (now - job.told_at < 0.2) // a part comes many times a second
        return;
    job.told_at = now;
    change([&](DownloaderState &s) {
        s.bytes = done;
        s.bytes_per_s = job.bytes_per_s;
    });
}

void ScanDownloader::wait_for_quiet(Job &job, bool first)
{
    bool records = job.watch.look(*remote_, now_s());
    if (first)
    {
        sleep(services_.first_look_s);
        records = job.watch.look(*remote_, now_s());
    }
    while (records)
    {
        set_copying(Copying::DlidarRecords);
        sleep(services_.look_again_s);
        records = job.watch.look(*remote_, now_s());
        job.since = 0.0;
    }
    set_copying(Copying::Goes);
    job.looked_at = now_s();
}

void ScanDownloader::pause_point()
{
    std::unique_lock<std::mutex> lock(mutex_);
    if (held_ && !stop_ && !closing_)
    {
        const Copying before = std::exchange(state_.copying, Copying::ScanIsProcessed);
        copies_ = false;
        lock.unlock();
        changed_();
        lock.lock();
        wake_.wait(lock, [this] { return !held_ || stop_ || closing_; });
        copies_ = true;
        if (wanted())
        {
            state_.copying = before;
            state_.bytes_per_s = 0.0;
        }
    }
    if (stop_ || closing_)
        throw Stopped();
}

void ScanDownloader::sleep(double seconds)
{
    {
        std::unique_lock<std::mutex> lock(mutex_);
        copies_ = false;
        wake_.wait_for(lock, std::chrono::duration<double>(seconds), [this] { return stop_ || closing_; });
        copies_ = true;
    }
    pause_point();
}

void ScanDownloader::stop_if_unwanted() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (!wanted())
        throw Stopped();
}

void ScanDownloader::set_copying(Copying copying)
{
    if (state().copying != copying)
        change([&](DownloaderState &s) { s.copying = copying; });
}

void ScanDownloader::change(const std::function<void(DownloaderState &)> &change)
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!wanted())
            return;
        change(state_);
    }
    changed_();
}
