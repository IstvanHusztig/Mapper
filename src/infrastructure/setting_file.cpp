#include "setting_file.h"

#include "setting_list.h"
#include "toml_config_repository.h"

#include <algorithm>
#include <charconv>
#include <chrono>
#include <cstddef>
#include <exception>
#include <fstream>
#include <iterator>
#include <string_view>
#include <system_error>
#include <thread>
#include <type_traits>
#include <variant>
#include <vector>

namespace fs = std::filesystem;

namespace
{
    struct Change
    {
        std::string section, name, value; // the value as a file gives it
    };

    template <typename T>
    std::string written(const T &value)
    {
        if constexpr (std::is_same_v<T, bool>)
            return value ? "true" : "false";
        else if constexpr (std::is_same_v<T, std::string>)
        {
            std::string text = "\"";
            for (const char c : value)
                text += c == '"' || c == '\\' ? std::string{'\\', c} : std::string{c};
            return text + "\"";
        }
        else
        {
            // the shortest that reads back as the same
            char buffer[64];
            std::string text(buffer, std::to_chars(buffer, buffer + sizeof(buffer), value).ptr);
            if (std::is_same_v<T, double> && text.find_first_not_of("-0123456789") == std::string::npos)
                text += ".0";
            return text;
        }
    }

    std::vector<Change> changes(OdometryConfig before, OdometryConfig after)
    {
        const std::vector<SettingGroup> a = setting_list(before), b = setting_list(after);
        std::vector<Change> out;
        for (std::size_t g = 0; g < a.size(); g++)
            for (std::size_t k = 0; k < a[g].settings.size(); k++)
            {
                const Setting &old = a[g].settings[k];
                std::visit([&](auto *value) {
                    if (*std::get<decltype(value)>(old.value) != *value)
                        out.push_back({b[g].name, old.name, written(*value)});
                }, b[g].settings[k].value);
            }
        return out;
    }

    std::string_view trimmed(std::string_view text)
    {
        const std::size_t first = text.find_first_not_of(" \t\r");
        return first == std::string_view::npos ? std::string_view() : text.substr(first, text.find_last_not_of(" \t\r") - first + 1);
    }

    // where a line's value ends: at its comment or its end, not at a # in quotes
    std::size_t value_end(std::string_view line, std::size_t from)
    {
        char quote = 0;
        std::size_t end = from;
        for (std::size_t k = from; k < line.size(); k++)
        {
            const char c = line[k];
            if (!quote && c == '#')
                break;
            if (quote == '"' && c == '\\')
                k++;
            else if (quote)
                quote = c == quote ? 0 : quote;
            else if (c == '"' || c == '\'')
                quote = c;
            if (k < line.size() && line[k] != ' ' && line[k] != '\t' && line[k] != '\r')
                end = k + 1;
        }
        return end;
    }

    void set(std::vector<std::string> &lines, const Change &change)
    {
        const std::string eol = !lines.empty() && lines.front().ends_with('\r') ? "\r" : "";
        std::string section;
        std::size_t header = std::string::npos;
        for (std::size_t n = 0; n < lines.size(); n++)
        {
            const std::string_view line = trimmed(lines[n]);
            if (line.starts_with('['))
            {
                section = trimmed(line.substr(1, line.find(']') - 1));
                if (section == change.section)
                    header = n;
                continue;
            }
            const std::size_t equals = lines[n].find('=');
            if (section != change.section || equals == std::string::npos || line.starts_with('#') || trimmed(std::string_view(lines[n]).substr(0, equals)) != change.name)
                continue;
            const std::size_t from = std::min(lines[n].find_first_not_of(" \t", equals + 1), lines[n].size());
            const std::size_t end = value_end(lines[n], from);
            lines[n].replace(from, end - from, change.value);
            return;
        }
        const std::string line = change.name + " = " + change.value + eol;
        if (header != std::string::npos)
        {
            lines.insert(lines.begin() + static_cast<std::ptrdiff_t>(header) + 1, line);
            return;
        }
        // before the empty rest after the last line's end
        if (!lines.empty() && lines.back().empty())
            lines.pop_back();
        lines.insert(lines.end(), {eol, "[" + change.section + "]" + eol, line, ""});
    }
}

std::string with_changed_settings(const std::string &text, const OdometryConfig &before, const OdometryConfig &after)
{
    std::vector<std::string> lines;
    for (std::size_t from = 0;;)
    {
        const std::size_t end = text.find('\n', from);
        lines.push_back(text.substr(from, end == std::string::npos ? end : end - from));
        if (end == std::string::npos)
            break;
        from = end + 1;
    }
    for (const Change &change : changes(before, after))
        set(lines, change);
    std::string out;
    for (std::size_t n = 0; n < lines.size(); n++)
        out += (n > 0 ? "\n" : "") + lines[n];
    return out;
}

bool save_changed_settings(const fs::path &file, const OdometryConfig &before, const OdometryConfig &after, std::string &why)
{
    fs::path temporary = file;
    temporary += ".tmp";
    std::error_code error;
    const auto failed = [&](const std::string &reason) {
        std::error_code ignored;
        fs::remove(temporary, ignored);
        why = reason;
        return false;
    };
    try
    {
        std::ifstream in(file, std::ios::binary);
        if (!in)
            return failed("it can't be read");
        const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        // read whole: a read that breaks off must not cut the file off
        if (!in.good() || text.size() != fs::file_size(file))
            return failed("it can't be read");
        in.close();
        {
            std::ofstream out(temporary, std::ios::binary);
            out << with_changed_settings(text, before, after);
            out.close();
            if (out.fail())
                return failed("its folder can't be written to");
        }
        OdometryConfig loaded;
        RunPaths paths;
        GuiPreferences gui;
        if (!TomlConfigRepository().load(temporary.string(), loaded, paths, gui))
            return failed("the changed file would not load");
        // all settings as in the GUI: what was changed has its new value, and the file still gives the others theirs
        const std::vector<Change> wanted = changes(before, after), wrong = changes(after, loaded);
        for (const Change &x : wrong)
            return failed(std::any_of(wanted.begin(), wanted.end(), [&](const Change &w) { return x.section == w.section && x.name == w.name; })
                              ? "the changed file would not give " + x.name + " its value"
                              : "the file itself was changed since it was loaded (" + x.name + "); load it again");
        // Windows refuses the replacement for a moment while another program (a virus scanner, the search indexer)
        // has the file open: try again for about a second before giving up
        for (int attempt = 0; attempt < 20; ++attempt)
        {
            fs::rename(temporary, file, error);
            if (!error)
                break;
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        if (error)
            return failed("it can't be replaced (" + error.message() + ")");
        return true;
    }
    catch (const std::exception &e)
    {
        return failed(e.what());
    }
}
