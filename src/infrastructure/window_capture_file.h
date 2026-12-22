#pragma once

// The window capture on disk (window_capture.h): window_capture_<from>-<to>s.bin in a CLI result folder, read back by
// dMapper --replay <file> <params.toml>. Binary, in the machine's byte order, so the doubles come back bit for bit. It
// holds the hash of the odometry settings it was made with (odometry_settings_hash), so a replay knows whether it runs
// with the same settings.

#include "odometry_config.h"
#include "window_capture.h"

#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

// false (and `why` says why) if the file can't be written. format_version: 0 = the current format; an older one only for
// tests that check older files still read
bool write_window_capture(const std::filesystem::path &file, const WindowCapture &capture, const OdometryConfig &config, std::string &why,
                          std::uint32_t format_version = 0);

// false (and `why` says why) if the file can't be read or isn't a window capture of this format; settings_hash: the
// odometry settings hash of the run that made it
bool read_window_capture(const std::filesystem::path &file, WindowCapture &capture, std::uint64_t &settings_hash, std::string &why);

// writes the capture of a CLI run into its output folder
class FolderWindowCaptureSink : public WindowCaptureSink
{
public:
    FolderWindowCaptureSink(std::filesystem::path folder, const OdometryConfig &config) : folder_(std::move(folder)), config_(config) {}
    bool write(const WindowCapture &capture, std::string &why) override;
    // the file a capture with these settings is written to
    std::filesystem::path file() const;

private:
    std::filesystem::path folder_;
    const OdometryConfig &config_;
};

// Whether the capturing run took the gyro bias from the rests, for the replay with the given settings. Format 3 says so
// in the file. An older file does not: it was made with the setting on exactly when its settings hash is the hash of the
// given settings with the setting on; if the hash is neither that nor the hash with the setting off (other odometry
// settings), it cannot be told, and `known` is false.
bool capture_took_gyro_bias_from_rests(const WindowCapture &capture, std::uint64_t capture_hash, const OdometryConfig &config, bool &known);

// the parts in which two captures differ, each compared bit for bit as the file holds it (range, first window, each
// window, points, state, reference points, the two NDT maps cell by cell in key order, the carry and its map points,
// outcomes); empty if equal.
// The known answer of a replay from a record (per-term-probes 19.2): the state it rebuilds against a run's own capture
std::vector<std::string> window_capture_differences(const WindowCapture &a, const WindowCapture &b);

// Why these settings cannot be replayed from this capture; empty: they can.
// The floor pattern's or the surface pattern's reference (the points of the windows before the range, ground_pattern.h,
// surface_pattern.h) is not in a capture;
// --replay-from rebuilds it from a run's record. And the replay runs the capture's own IMU values: whether the bias of the
// rests was taken out is the capturing run's, and cannot be switched here (code-review R39, R44, R48). A file before
// format 3 does not say: it is read from the capture's settings hash, and when that cannot tell (other odometry
// settings) the setting must be off, as it was in every capture made before the setting existed.
std::string capture_replay_refusal(const WindowCapture &capture, std::uint64_t hash, const OdometryConfig &config);
