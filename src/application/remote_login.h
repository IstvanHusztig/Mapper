#pragma once

// Logging in to a dLidar (application layer; change scan-downloader, D3): who answers is seen before a password is sent,
// and the password is kept by the system's password store only. Adapters: SftpScanner, WindowsPasswordStore.

#include "remote_scanner.h"

#include <cstddef>
#include <algorithm>
#include <optional>
#include <string>
#include <string_view>

// the memory a password was in, before it is given back; volatile, or the compiler may leave it out
inline void wipe(std::string &secret)
{
    volatile char *p = secret.data();
    for (std::size_t k = 0; k < secret.size(); k++)
        p[k] = 0;
    secret.clear();
}

// one device under both names: the network makes no difference between "ONE.local", "one.local" and "one.local."
inline bool same_host(std::string_view a, std::string_view b)
{
    const auto without_dot = [](std::string_view host) { return host.ends_with('.') ? host.substr(0, host.size() - 1) : host; };
    const auto lower = [](char c) { return c >= 'A' && c <= 'Z' ? static_cast<char>(c + 32) : c; };
    return std::ranges::equal(without_dot(a), without_dot(b), {}, lower, lower);
}

// who answered: the same dLidar has the same key until its card is written anew
struct HostKey
{
    std::string type;        // "ecdsa-sha2-nistp256" ...
    std::string fingerprint; // "SHA256:..." as ssh shows it
    bool operator==(const HostKey &) const = default;
};

// a dLidar reached, with the encryption agreed on; listing and reading only after login()
class RemoteLogin : public RemoteScanner
{
public:
    virtual const HostKey &host_key() const = 0;
    // the encryption agreed on, for the log
    virtual std::string methods() const = 0;
    // Throws RemoteError: Refused for a wrong name or password. The caller keeps and wipes the password.
    virtual void login(const std::string &user, const std::string &password) = 0;
};

class PasswordStore
{
public:
    virtual ~PasswordStore() = default;
    virtual std::optional<std::string> find(const std::string &host, const std::string &user) const = 0;
    // false if the system refused it
    virtual bool save(const std::string &host, const std::string &user, const std::string &password) = 0;
    virtual void forget(const std::string &host, const std::string &user) = 0;
};
