// File dialogs of the GUI (presentation layer), from HDMapping core's pfd_wrapper (retire-core).
#pragma once
#include <filesystem>
#include <vector>
#include <string>
namespace mandeye::fd{
    namespace internal
    {
        static  std::string lastLocationHint = ".";//"C:\\";
    }
    const std::vector<std::string> LAS_LAZ_filter = {"LASzip file (*.laz)", "*.laz", "LAS file (*.las)", "*.las", "All files", "*"};

    const std::vector<std::string> Toml_filter = {"TOML file (*.toml)", "*.toml"};

    // the one file picked; empty: none
    std::vector<std::string> OpenFileDialog(const std::string& title, const std::vector<std::string>&filter);
    // defaultFileName: UTF-8, a name in the folder last used or a whole path
    std::filesystem::path SaveFileDialog(const std::string& title, const std::vector<std::string>& filter, const std::string& defaultExtension = "", const std::string& defaultFileName = "");
    std::string SelectFolder(const std::string& title);

    void OutOfMemMessage();
}
