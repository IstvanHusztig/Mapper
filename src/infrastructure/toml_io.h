#ifndef _TOML_IO_H_
#define _TOML_IO_H_

#include "toml.hpp"
#include <map>
#include <set>
#include <variant>
#include <vector>

#include <string>
#include "odometry_config.h"

class TomlIO
{
public:
    TomlIO() { ; };
    ~TomlIO() { ; };

    using ParamValue = std::variant<
        bool OdometryConfig::*,
        double OdometryConfig::*,
        int OdometryConfig::*,
        std::string OdometryConfig::*>;

    // views of the table of settings (src/domain/setting_rules.h), made once: a setting's name -> where its value is kept
    const std::map<std::string, ParamValue> &POINTERS = config_members();
    const std::map<std::string, std::string RunPaths::*> &RUN_PATH_POINTERS = path_members();                         // [paths]
    const std::map<std::string, double TaitBryanPose::*> &MOTION_MODEL_CORRECTION_POINTERS = correction_members();
    const std::map<std::string, std::vector<std::string>> &CATEGORIES = sections(); // the file's sections, without the grids


    bool SaveParametersToTomlFile(const std::string &filepath, const OdometryConfig &params, const RunPaths &paths, const GuiPreferences &gui);
    
    // Version validation and handling functions
    struct VersionInfo {
        std::string software_version;
        std::string config_version;
        std::string build_date;
        bool found = false;
    };
    
    VersionInfo CheckConfigVersion(const std::string &filepath);
    bool IsVersionCompatible(const std::string &file_version, const std::string &current_version);
    void HandleMissingVersion(OdometryConfig &params);
    
    void read_grid_params(NdtGridParameters &grid, const toml::table *grid_tbl);
    std::string load_error;                // of the last load, as printed; empty: loaded
    std::vector<std::string> ignored_keys; // of the last load: retired settings
    // keeps and prints why; false
    bool refuse(const std::string &why);
    bool LoadParametersFromTomlFile(const std::string &filepath, OdometryConfig &params, RunPaths &paths, GuiPreferences &gui);
    // every key the loader would not read: unknown sections and keys, a key in another section than its own, a value of
    // the wrong type (a double accepts an integer), a retired setting at a value other than the one its removal kept.
    // Empty when the file is fully readable. A retired setting at that value goes to `ignored` instead (when not null).
    std::vector<std::string> check_keys(const toml::table &tbl, std::vector<std::string> *ignored = nullptr) const;

private:
    static const std::map<std::string, ParamValue> &config_members();
    static const std::map<std::string, std::string RunPaths::*> &path_members();
    static const std::map<std::string, double TaitBryanPose::*> &correction_members();
    static const std::map<std::string, std::vector<std::string>> &sections();
};

#endif