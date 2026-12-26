#pragma once

// dLidar's password in Windows' Credential Manager, under the user's Windows account (change scan-downloader, D3): shown
// there as "dMapper: <user>@<host>". It is never in a file of dMapper's.

#include <remote_login.h>

class WindowsPasswordStore : public PasswordStore
{
public:
    std::optional<std::string> find(const std::string &host, const std::string &user) const override;
    bool save(const std::string &host, const std::string &user, const std::string &password) override;
    void forget(const std::string &host, const std::string &user) override;
};
