#include "downloader_tab.h"

#include <sstream>
#include <utility>

namespace
{
    using Link = DownloaderState::Link;

    struct KnownKey
    {
        std::string host;
        HostKey key;
    };
    std::vector<KnownKey> read_keys(const std::string &known_keys)
    {
        std::vector<KnownKey> keys;
        std::istringstream all(known_keys);
        for (std::string one; std::getline(all, one, ';');)
        {
            KnownKey k;
            if (std::istringstream(one) >> k.host >> k.key.type >> k.key.fingerprint)
                keys.push_back(k);
        }
        return keys;
    }
}

std::optional<HostKey> known_key(const std::string &known_keys, const std::string &host)
{
    for (const KnownKey &k : read_keys(known_keys))
        if (same_host(k.host, host))
            return k.key;
    return std::nullopt;
}

std::string with_known_key(const std::string &known_keys, const std::string &host, const HostKey &key)
{
    std::string text;
    for (const KnownKey &k : read_keys(known_keys))
        if (!same_host(k.host, host))
            text += k.host + " " + k.key.type + " " + k.key.fingerprint + ";";
    return text + host + " " + key.type + " " + key.fingerprint;
}

DownloaderTab::DownloaderTab(ScanDownloader &downloader, DownloaderSettings &settings, std::function<void()> changed)
    : downloader_(downloader), settings_(settings), search_(std::move(changed))
{
    form_.host = settings.host;
    form_.user = settings.user;
    form_.destination = settings.destination;
}

void DownloaderTab::update(bool open, bool in_front)
{
    downloader_.set_destination(form_.destination);
    settings_.destination = form_.destination;
    view_.state = downloader_.state();
    const Link link = view_.state.link;
    if (!open && link != Link::Off)
        downloader_.disconnect();
    search_.search(open && in_front && link != Link::Connected);
    view_.found = search_.found();
    if (link == Link::Connected)
    {
        settings_.host = view_.state.host;
        settings_.user = view_.state.user;
        settings_.known_keys = with_known_key(settings_.known_keys, view_.state.host, view_.state.key);
        password_of_.clear(); // it may have been stored just now
    }
    else if (open)
        look_for_password();
}

void DownloaderTab::look_for_password()
{
    const std::string login = form_.user + "@" + form_.host;
    if (login == password_of_)
        return;
    password_of_ = login;
    view_.password_stored = !form_.user.empty() && known_key(settings_.known_keys, form_.host) && downloader_.password_stored(form_.host, form_.user);
}

std::string DownloaderTab::holds() const
{
    return view_.state.link == Link::Off ? "" : view_.state.host;
}

void DownloaderTab::connect()
{
    // with a space at its end the known key would not be found again
    const char *spaces = " \t\r\n";
    form_.host.erase(0, form_.host.find_first_not_of(spaces));
    form_.host.erase(form_.host.find_last_not_of(spaces) + 1);
    ScanDownloader::Login login{form_.host, form_.user, form_.password, known_key(settings_.known_keys, form_.host)};
    for (const FoundScanner &found : view_.found)
        if (same_host(found.host, form_.host))
            login.folder = found.folder;
    downloader_.connect(login);
    wipe(form_.password);
    wipe(login.password);
}

void DownloaderTab::pick(const FoundScanner &found)
{
    if (!same_host(form_.host, found.host))
        wipe(form_.password); // typed for the one before
    form_.host = found.host;
    look_for_password();
    if (view_.password_stored && !found.newer)
        connect();
}

void DownloaderTab::act(const DownloadRequest &request)
{
    if (request.pick)
        pick(*request.pick);
    if (request.connect)
        connect();
    if (request.accept_key)
        downloader_.accept_key();
    if (request.disconnect)
        downloader_.disconnect();
    if (request.list_again)
        downloader_.list_again();
    if (request.forget_password)
    {
        downloader_.forget_password(form_.host, form_.user);
        password_of_.clear();
    }
    if (request.download)
        downloader_.set_download(request.download->row, request.download->on);
    if (request.process)
        downloader_.set_process(request.process->row, request.process->on);
    if (request.start)
        downloader_.start();
    if (request.stop)
        downloader_.stop();
}
