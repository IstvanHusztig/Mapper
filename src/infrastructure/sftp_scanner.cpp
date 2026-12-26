#include "sftp_scanner.h"

#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <winsock2.h>
#include <ws2tcpip.h>

#include <libssh2.h>
#include <libssh2_sftp.h>

#include <algorithm>
#include <functional>
#include <mutex>
#include <string_view>

namespace
{
using Kind = RemoteError::Kind;

constexpr long connect_seconds = 5;       // per address of the host
constexpr long answer_milliseconds = 20000; // without any answer the connection counts as lost

// Windows' sockets and libssh2, set up once for the program
void start_libraries()
{
    static std::once_flag once;
    std::call_once(once, [] {
        WSADATA data;
        WSAStartup(MAKEWORD(2, 2), &data);
        libssh2_init(0);
    });
}

bool connect_within(SOCKET socket, const addrinfo &address, long seconds)
{
    u_long nonblocking = 1, blocking = 0;
    ioctlsocket(socket, FIONBIO, &nonblocking);
    if (::connect(socket, address.ai_addr, static_cast<int>(address.ai_addrlen)) != 0)
    {
        if (WSAGetLastError() != WSAEWOULDBLOCK)
            return false;
        fd_set done, failed;
        FD_ZERO(&done);
        FD_ZERO(&failed);
        FD_SET(socket, &done);
        FD_SET(socket, &failed);
        const timeval limit{seconds, 0};
        if (select(0, nullptr, &done, &failed, &limit) <= 0 || FD_ISSET(socket, &failed))
            return false;
    }
    ioctlsocket(socket, FIONBIO, &blocking);
    return true;
}

SOCKET connect_to(const std::string &host, int port)
{
    addrinfo hints{};
    hints.ai_socktype = SOCK_STREAM;
    addrinfo *found = nullptr;
    if (getaddrinfo(host.c_str(), std::to_string(port).c_str(), &hints, &found) != 0)
        throw RemoteError(Kind::NotReached, "No device named \"" + host + "\" was found in the network.");
    const std::unique_ptr<addrinfo, decltype(&freeaddrinfo)> addresses(found, freeaddrinfo);
    for (const addrinfo *a = found; a; a = a->ai_next)
    {
        const SOCKET socket = ::socket(a->ai_family, a->ai_socktype, a->ai_protocol);
        if (socket == INVALID_SOCKET)
            continue;
        if (connect_within(socket, *a, connect_seconds))
            return socket;
        closesocket(socket);
    }
    throw RemoteError(Kind::NotReached, "\"" + host + "\" does not answer. Is it switched on and in the same network?");
}

std::string base64(const unsigned char *bytes, std::size_t size)
{
    static constexpr std::string_view letters = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string out;
    for (std::size_t i = 0; i < size; i += 3)
    {
        const std::size_t have = std::min<std::size_t>(3, size - i);
        unsigned three = bytes[i] << 16;
        three |= have > 1 ? bytes[i + 1] << 8 : 0;
        three |= have > 2 ? bytes[i + 2] : 0;
        for (std::size_t k = 0; k <= have; ++k) // as ssh writes it: without "=" at the end
            out += letters[(three >> (18 - 6 * k)) & 63];
    }
    return out;
}

const char *type_name(int type)
{
    switch (type)
    {
    case LIBSSH2_HOSTKEY_TYPE_RSA: return "ssh-rsa";
    case LIBSSH2_HOSTKEY_TYPE_ECDSA_256: return "ecdsa-sha2-nistp256";
    case LIBSSH2_HOSTKEY_TYPE_ECDSA_384: return "ecdsa-sha2-nistp384";
    case LIBSSH2_HOSTKEY_TYPE_ECDSA_521: return "ecdsa-sha2-nistp521";
    case LIBSSH2_HOSTKEY_TYPE_ED25519: return "ssh-ed25519";
    default: return "unknown";
    }
}
} // namespace

struct SftpScanner::Connection
{
    SOCKET socket = INVALID_SOCKET;
    LIBSSH2_SESSION *session = nullptr;
    LIBSSH2_SFTP *sftp = nullptr;
    HostKey key;

    ~Connection()
    {
        if (session)
            libssh2_session_set_timeout(session, 2000); // a lost connection must not hold up the closing
        if (sftp)
            libssh2_sftp_shutdown(sftp);
        if (session)
        {
            libssh2_session_disconnect(session, "done");
            libssh2_session_free(session);
        }
        if (socket != INVALID_SOCKET)
            closesocket(socket);
    }

    [[noreturn]] void fail(const std::string &what) const
    {
        const int error = libssh2_session_last_errno(session);
        if (error == LIBSSH2_ERROR_SFTP_PROTOCOL)
        {
            const unsigned long status = libssh2_sftp_last_error(sftp);
            const bool missing = status == LIBSSH2_FX_NO_SUCH_FILE || status == LIBSSH2_FX_NO_SUCH_PATH;
            throw RemoteError(missing ? Kind::NotFound : Kind::Other,
                              what + (missing ? ": it is not there (any more)." : ": dLidar refused it (SFTP status " + std::to_string(status) + ")."));
        }
        char *text = nullptr;
        libssh2_session_last_error(session, &text, nullptr, 0);
        throw RemoteError(Kind::Lost, what + ": the connection was lost (" + (text ? text : "no reason given") + ").");
    }
};

namespace
{
class SftpReader : public RemoteReader
{
public:
    SftpReader(LIBSSH2_SFTP_HANDLE *file, std::function<void()> fail) : file_(file), fail_(std::move(fail)) {}
    ~SftpReader() override { libssh2_sftp_close(file_); }
    std::size_t read(char *to, std::size_t size) override
    {
        const ssize_t got = libssh2_sftp_read(file_, to, size);
        if (got < 0)
            fail_();
        return static_cast<std::size_t>(got);
    }

private:
    LIBSSH2_SFTP_HANDLE *file_;
    std::function<void()> fail_; // throws
};
} // namespace

SftpScanner::SftpScanner(const std::string &host, int port, const std::string &ciphers) : connection_(std::make_unique<Connection>())
{
    start_libraries();
    Connection &c = *connection_;
    c.socket = connect_to(host, port);
    c.session = libssh2_session_init();
    if (!c.session)
        throw RemoteError(Kind::Other, "The connection could not be prepared.");
    if (!ciphers.empty())
        for (const int direction : {LIBSSH2_METHOD_CRYPT_CS, LIBSSH2_METHOD_CRYPT_SC})
            if (libssh2_session_method_pref(c.session, direction, ciphers.c_str()) != 0)
                throw RemoteError(Kind::Other, "The encryption " + ciphers + " is not offered here.");
    libssh2_session_set_blocking(c.session, 1);
    libssh2_session_set_timeout(c.session, answer_milliseconds);
    if (libssh2_session_handshake(c.session, c.socket) != 0)
    {
        char *text = nullptr;
        libssh2_session_last_error(c.session, &text, nullptr, 0);
        throw RemoteError(Kind::NotReached, "\"" + host + "\" answers, but no secure connection came about (" + (text ? text : "no reason given") + ").");
    }
    int type = LIBSSH2_HOSTKEY_TYPE_UNKNOWN;
    std::size_t length = 0;
    libssh2_session_hostkey(c.session, &length, &type);
    const char *hash = libssh2_hostkey_hash(c.session, LIBSSH2_HOSTKEY_HASH_SHA256);
    if (!hash)
        throw RemoteError(Kind::Other, "\"" + host + "\" did not show its key.");
    c.key = {type_name(type), "SHA256:" + base64(reinterpret_cast<const unsigned char *>(hash), 32)};
}

SftpScanner::~SftpScanner() = default;

const HostKey &SftpScanner::host_key() const { return connection_->key; }

std::string SftpScanner::methods() const
{
    std::string out;
    for (const int method : {LIBSSH2_METHOD_KEX, LIBSSH2_METHOD_HOSTKEY, LIBSSH2_METHOD_CRYPT_SC, LIBSSH2_METHOD_MAC_SC})
    {
        const char *name = libssh2_session_methods(connection_->session, method);
        out += (out.empty() ? "" : ", ") + std::string(name ? name : "none");
    }
    return out;
}

void SftpScanner::login(const std::string &user, const std::string &password)
{
    Connection &c = *connection_;
    const int result = libssh2_userauth_password_ex(c.session, user.data(), static_cast<unsigned>(user.size()), password.data(),
                                                    static_cast<unsigned>(password.size()), nullptr);
    if (result == LIBSSH2_ERROR_AUTHENTICATION_FAILED)
        throw RemoteError(Kind::Refused, "dLidar refused the user name or the password, or its login by password is switched off.");
    if (result != 0)
        c.fail("Login");
    c.sftp = libssh2_sftp_init(c.session);
    if (!c.sftp)
        throw RemoteError(Kind::Other, "Logged in, but dLidar does not offer file transfer (SFTP).");
}

std::vector<RemoteEntry> SftpScanner::list(const std::string &folder)
{
    Connection &c = *connection_;
    LIBSSH2_SFTP_HANDLE *opened = libssh2_sftp_opendir(c.sftp, folder.c_str());
    if (!opened)
        c.fail("Folder \"" + folder + "\"");
    const std::unique_ptr<LIBSSH2_SFTP_HANDLE, int (*)(LIBSSH2_SFTP_HANDLE *)> handle(opened, libssh2_sftp_close_handle);
    std::vector<RemoteEntry> entries;
    std::string name(4096, '\0');
    for (;;)
    {
        LIBSSH2_SFTP_ATTRIBUTES a{};
        const int length = libssh2_sftp_readdir(opened, name.data(), name.size(), &a);
        if (length < 0)
            c.fail("Folder \"" + folder + "\"");
        if (length == 0)
            return entries;
        RemoteEntry entry{name.substr(0, static_cast<std::size_t>(length)), false, 0, 0};
        if (entry.name == "." || entry.name == "..")
            continue;
        entry.folder = (a.flags & LIBSSH2_SFTP_ATTR_PERMISSIONS) && LIBSSH2_SFTP_S_ISDIR(a.permissions);
        entry.size = (a.flags & LIBSSH2_SFTP_ATTR_SIZE) ? a.filesize : 0;
        entry.modified_s = (a.flags & LIBSSH2_SFTP_ATTR_ACMODTIME) ? static_cast<std::int64_t>(a.mtime) : 0;
        entries.push_back(std::move(entry));
    }
}

std::unique_ptr<RemoteReader> SftpScanner::open(const std::string &path, std::uint64_t offset)
{
    Connection &c = *connection_;
    LIBSSH2_SFTP_HANDLE *file = libssh2_sftp_open(c.sftp, path.c_str(), LIBSSH2_FXF_READ, 0);
    if (!file)
        c.fail("File \"" + path + "\"");
    libssh2_sftp_seek64(file, offset);
    return std::make_unique<SftpReader>(file, [&c, path] { c.fail("File \"" + path + "\""); });
}
