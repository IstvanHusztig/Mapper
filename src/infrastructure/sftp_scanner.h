#pragma once

// dLidar over SFTP (libssh2 with Windows' encryption functions; change scan-downloader, D1 and D3). Connecting has two
// steps, so that the caller sees whose key answers before a password is sent. Read only: nothing here writes.

#include <remote_login.h>

#include <memory>
#include <string>

class SftpScanner : public RemoteLogin
{
public:
    // Reaches the host and agrees on the encryption; no user name or password is sent. Throws RemoteError.
    // ciphers: only these, by their SSH names with "," between them (empty: the library's order).
    SftpScanner(const std::string &host, int port = 22, const std::string &ciphers = "");
    ~SftpScanner() override;
    SftpScanner(const SftpScanner &) = delete;
    SftpScanner &operator=(const SftpScanner &) = delete;

    const HostKey &host_key() const override;
    std::string methods() const override;
    void login(const std::string &user, const std::string &password) override;

    std::vector<RemoteEntry> list(const std::string &folder) override;
    std::unique_ptr<RemoteReader> open(const std::string &path, std::uint64_t offset) override;

private:
    struct Connection;
    std::unique_ptr<Connection> connection_;
};
