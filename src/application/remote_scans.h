#pragma once

// Which scans a dLidar holds, which of them can be fetched, and whether it is recording (change scan-downloader, D5).
// The rules are dLidar's own (its agent's answers of 2026-12-26). Tests: tests/remote_scans_test.cpp.

#include "remote_scanner.h"

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

struct RemoteFile
{
    std::string name;
    std::uint64_t size = 0;
    bool operator==(const RemoteFile &) const = default;
};

struct RemoteScan
{
    std::string name; // the folder's name on dLidar: the phone can change it
    std::int64_t modified_s = 0;
    // What is fetched of it, the small files first: timingNNNN.json (dLidars before it have none), imuNNNN.csv,
    // lidarNNNN.laz. Empty if the scan can't be fetched.
    std::vector<RemoteFile> files;
    std::string problem; // why it can't be fetched; empty: it can
    // the scan's identity: when it began, in ns, from its timing file (epoch_offset_ns); none in old scans
    std::optional<std::int64_t> began_ns;

    bool can_be_fetched() const { return problem.empty(); }
    std::uint64_t bytes() const;
};

// one scan folder's listing: finished when it holds lidarNNNN.laz and no points_tempNNNN.bin
RemoteScan judge_scan(const RemoteEntry &folder, const std::vector<RemoteEntry> &files);
// "epoch_offset_ns" of a timing file's text
std::optional<std::int64_t> began_of(const std::string &timing_json);
// every scan folder directly in root, the newest first, with their identities. Files lying in root itself are not scans.
std::vector<RemoteScan> list_scans(RemoteScanner &scanner, const std::string &root);

// Whether dLidar records or saves a scan: any file of an unfinished recording (no LAZ yet, or still with its points_temp)
// grows between two looks. One in which nothing grows is a leftover and means nothing.
class RecordingWatch
{
public:
    explicit RecordingWatch(std::string root) : root_(std::move(root)) {}
    // Looks once; now_s: any steady clock. True while a scan is recorded or saved, which the first look can't tell yet.
    bool look(RemoteScanner &scanner, double now_s);

private:
    struct Folder
    {
        std::int64_t modified_s = 0;
        std::map<std::string, std::uint64_t> written; // the files of an unfinished recording
    };
    std::optional<std::map<std::string, std::uint64_t>> files_written(RemoteScanner &scanner, const std::string &folder) const;
    bool grown(const Folder &before, const Folder &now) const;

    std::string root_;
    bool looked_ = false;
    std::map<std::string, Folder> folders_;
    std::map<std::string, double> recording_; // the folders seen growing, and when they last did
};
