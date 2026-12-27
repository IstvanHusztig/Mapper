// composition root of dMapper.exe, the window: no console (a Windows program, the user, 2026-12-16). The command line is
// dMapper-cmd.exe (src/main.cpp); given arguments, this one says so and exits 2 without opening a window, so that a script
// that still calls dMapper.exe with a command line fails at once instead of waiting for a window to be closed.

#include "app.h"

#include "file_dialogs.h"

#include <portable-file-dialogs.h>

#include <cstdio>
#include <exception>
#include <iostream>
#include <new>
#include <string>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN // portable-file-dialogs defines it too
#define WIN32_LEAN_AND_MEAN
#endif
#define NOMINMAX
#include <windows.h>
#endif

namespace
{
    // a message for the terminal or the script that started this program: a Windows program has no console of its own,
    // so it writes to the parent's (a handle it was given, else the console of the terminal it was started from); started
    // from Explorer (a folder dropped on it, a shortcut with arguments) there is neither, and a message box says it
    // (master review of c6e9b53e)
    void tell_caller(const std::string &text)
    {
#ifdef _WIN32
        const HANDLE given = GetStdHandle(STD_ERROR_HANDLE);
        if (given == nullptr || given == INVALID_HANDLE_VALUE)
        {
            FILE *stream = nullptr;
            if (!AttachConsole(ATTACH_PARENT_PROCESS) || freopen_s(&stream, "CONOUT$", "w", stderr) != 0)
            {
                pfd::message("dMapper", text, pfd::choice::ok, pfd::icon::info).result();
                return;
            }
            std::cerr.clear();
        }
#endif
        std::cerr << text << std::endl;
    }
}

int main(int argc, char *argv[])
{
    if (argc > 1)
    {
        tell_caller(std::string(argv[0]) + " is dMapper's window and takes no arguments; the command line is dMapper-cmd.exe:\n"
                                           "dMapper-cmd <input_folder> <params.toml> <output_folder> (dMapper-cmd without arguments lists the rest)");
        return 2;
    }
    try
    {
        return run_gui();
    }
    catch (const std::bad_alloc &e)
    {
        std::cerr << "System is out of memory : " << e.what() << std::endl;
        mandeye::fd::OutOfMemMessage();
    }
    catch (const std::exception &e)
    {
        std::cerr << "Fatal error: " << e.what() << std::endl;
        pfd::message("dMapper", std::string("dMapper stopped: ") + e.what(), pfd::choice::ok, pfd::icon::error).result();
    }
    catch (...)
    {
        std::cerr << "Unknown fatal error occurred." << std::endl;
        pfd::message("dMapper", "dMapper stopped: an unknown error", pfd::choice::ok, pfd::icon::error).result();
    }
    return 1;
}
