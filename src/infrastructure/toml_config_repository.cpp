#include "toml_config_repository.h"

#include "dmapper_version.h"

#include "toml_io.h"

bool TomlConfigRepository::load(const std::string &location, OdometryConfig &config, RunPaths &paths, GuiPreferences &gui)
{
    TomlIO toml_io;
    const bool loaded = toml_io.LoadParametersFromTomlFile(location, config, paths, gui);
    load_error_ = toml_io.load_error;
    ignored_keys_ = toml_io.ignored_keys;
    return loaded;
}

std::string TomlConfigRepository::version_warning(const std::string &location)
{
    TomlIO toml_io;
    const TomlIO::VersionInfo file = toml_io.CheckConfigVersion(location);
    if (!file.found)
        return "The file names no dMapper version.";
    const std::string build = dmapper_version();
    if (toml_io.IsVersionCompatible(file.software_version, build))
        return {};
    return "The file was written for dMapper " + file.software_version + ", this is " + build + ".";
}

bool TomlConfigRepository::save(const std::string &location, const OdometryConfig &config, const RunPaths &paths, const GuiPreferences &gui)
{
    TomlIO toml_io;
    return toml_io.SaveParametersToTomlFile(location, config, paths, gui);
}
