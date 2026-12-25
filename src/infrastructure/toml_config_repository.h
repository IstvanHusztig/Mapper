#pragma once

// ConfigRepository adapter: settings as TOML files (infrastructure), through TomlIO.

#include "output_ports.h"

#include <string>
#include <vector>

class TomlConfigRepository : public ConfigRepository
{
public:
    bool load(const std::string &location, OdometryConfig &config, RunPaths &paths, GuiPreferences &gui) override;
    // of the last load(): why the file could not be read, or was refused; and its keys that are read no more
    const std::string &load_error() const { return load_error_; }
    const std::vector<std::string> &ignored_keys() const { return ignored_keys_; }
    // why the file's version doesn't fit this build's (the warning load() prints), or empty
    std::string version_warning(const std::string &location);
    bool save(const std::string &location, const OdometryConfig &config, const RunPaths &paths, const GuiPreferences &gui) override;

private:
    std::string load_error_;
    std::vector<std::string> ignored_keys_;
};
