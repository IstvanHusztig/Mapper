#include "windows_password_store.h"

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>

#include <wincred.h>

#include <filesystem>
#include <memory>

namespace
{
// path reads UTF-8 as UTF-8 here (dmapper_utf8)
std::wstring wide(const std::string &text)
{
    return std::filesystem::path(std::u8string(text.begin(), text.end())).wstring();
}
std::wstring target(const std::string &host, const std::string &user)
{
    return L"dMapper: " + wide(user + "@" + host);
}
} // namespace

std::optional<std::string> WindowsPasswordStore::find(const std::string &host, const std::string &user) const
{
    CREDENTIALW *read = nullptr;
    if (!CredReadW(target(host, user).c_str(), CRED_TYPE_GENERIC, 0, &read))
        return std::nullopt;
    const std::unique_ptr<CREDENTIALW, decltype(&CredFree)> credential(read, CredFree);
    std::string password(reinterpret_cast<const char *>(credential->CredentialBlob), credential->CredentialBlobSize);
    SecureZeroMemory(credential->CredentialBlob, credential->CredentialBlobSize);
    return password;
}

bool WindowsPasswordStore::save(const std::string &host, const std::string &user, const std::string &password)
{
    std::wstring name = target(host, user), user_name = wide(user);
    CREDENTIALW credential{};
    credential.Type = CRED_TYPE_GENERIC;
    credential.TargetName = name.data();
    credential.UserName = user_name.data();
    credential.CredentialBlob = reinterpret_cast<BYTE *>(const_cast<char *>(password.data())); // only read
    credential.CredentialBlobSize = static_cast<DWORD>(password.size());
    credential.Persist = CRED_PERSIST_LOCAL_MACHINE; // of this Windows user, on this PC only
    return CredWriteW(&credential, 0) != FALSE;
}

void WindowsPasswordStore::forget(const std::string &host, const std::string &user)
{
    CredDeleteW(target(host, user).c_str(), CRED_TYPE_GENERIC, 0);
}
#else
std::optional<std::string> WindowsPasswordStore::find(const std::string &, const std::string &) const { return std::nullopt; }
bool WindowsPasswordStore::save(const std::string &, const std::string &, const std::string &) { return false; }
void WindowsPasswordStore::forget(const std::string &, const std::string &) {}
#endif
