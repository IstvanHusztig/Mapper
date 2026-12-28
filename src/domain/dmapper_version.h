#pragma once

// dMapper's version, set in the top-level CMakeLists.txt. The result files carry it in their names and contents; the
// window shows it in its title and status bar.

#include <string>

#if !defined(DMAPPER_VERSION)
#error "dMapper's version is not defined: set DMAPPER_VERSION_MAJOR/MINOR/LETTER in the top-level CMakeLists.txt."
#endif

// year.release and the letter of a version before the final one, e.g. "27.1a"
inline std::string dmapper_version()
{
    return DMAPPER_VERSION;
}
