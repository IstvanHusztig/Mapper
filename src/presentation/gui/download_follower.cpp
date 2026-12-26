#include "download_follower.h"

#include <filesystem>
#include <utility>
#include <vector>

DownloadFollower::DownloadFollower(GuiViewModel &view_model, RunFollower &runs, TabBook &tabs, std::string processing_type)
    : view_model_(view_model), runs_(runs), tabs_(tabs), processing_type_(std::move(processing_type))
{
}

bool DownloadFollower::update()
{
    const std::vector<std::filesystem::path> scans = view_model_.downloader().take_to_process();
    for (const std::filesystem::path &scan : scans)
    {
        const std::uint64_t tab = tabs_.add_behind(processing_type_, scan.string(), scan.filename().string());
        view_model_.select_setup(tab);
        if (view_model_.pick_recording(scan.string())) // else its tab says why
            runs_.start();
    }
    return !scans.empty();
}
