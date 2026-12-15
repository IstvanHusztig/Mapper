#include "file_dialogs.h"
#include <portable-file-dialogs.h>
#include <filesystem>
#include <cassert>
#include <string>
#ifdef _WIN32
#include <windows.h>
#endif

namespace
{
    // The dialogs (portable-file-dialogs) take and give paths in UTF-8; the rest of dMapper takes a path's narrow
    // string in the system's code page, as std::filesystem::path(std::string) reads it (a folder with an umlaut was
    // not found, the user 2026-12-15). A name the code page can't hold stays UTF-8 and is reported where it's opened.
    std::filesystem::path from_utf8(const std::string &text)
    {
        return std::filesystem::path(std::u8string(reinterpret_cast<const char8_t *>(text.data()), text.size()));
    }

    std::string utf8_of(const std::filesystem::path &path)
    {
        const std::u8string text = path.u8string();
        return std::string(text.begin(), text.end());
    }

    // A letter outside the code page (the user's folder erdő, 2026-12-15: ő is not in 1252) is replaced by Windows' short
    // name of the path (ERD~1), which is plain ASCII; without one (short names switched off on the drive) it stays UTF-8
    // and is reported where it's opened.
    std::string native(const std::filesystem::path &path)
    {
        try
        {
            return path.string();
        }
        catch (const std::exception &)
        {
        }
#ifdef _WIN32
        const std::wstring wide = path.wstring();
        const DWORD size = GetShortPathNameW(wide.c_str(), nullptr, 0);
        if (size > 0)
        {
            std::wstring short_name(size, L'\0');
            const DWORD written = GetShortPathNameW(wide.c_str(), short_name.data(), size);
            if (written > 0 && written < size)
            {
                short_name.resize(written);
                try
                {
                    return std::filesystem::path(short_name).string();
                }
                catch (const std::exception &)
                {
                }
            }
        }
#endif
        return utf8_of(path);
    }
}

namespace mandeye::fd{
  std::string OpenFileDialogOneFile(const std::string& title, const std::vector<std::string>&filter)
  {
      auto sel = OpenFileDialog(title, filter, false);
      if (sel.empty())
        return "";

      return std::filesystem::path(sel.back()).lexically_normal().string();
  }

  std::vector<std::string> OpenFileDialog(const std::string& title, const std::vector<std::string>&filter, bool multiselect)
    {
        std::vector<std::string> files;
        static std::shared_ptr<pfd::open_file> open_file;
        
        files = pfd::open_file(title, internal::lastLocationHint, filter, multiselect).result();

        for (auto& f : files)
        {
            const std::filesystem::path pfile = from_utf8(f).lexically_normal();
            if (pfile.has_parent_path())
                internal::lastLocationHint = utf8_of(pfile.parent_path());
            f = native(pfile);
        }
        return files;
    }

  std::string SaveFileDialog(const std::string& title, const std::vector<std::string>& filter, const std::string& defaultExtension, const std::string& defaultFileName)
  {
      std::string file;
      static std::shared_ptr<pfd::save_file> save_file;

      // build default path (directory + suggested filename)
      std::string defaultPath = internal::lastLocationHint;
      if (!defaultFileName.empty()) {
          defaultPath = utf8_of(from_utf8(internal::lastLocationHint) / std::filesystem::path(defaultFileName));
      }

      file = pfd::save_file(title, defaultPath, filter).result();

      if (file.empty())
		  return file;

      std::filesystem::path pfile = from_utf8(file);
      if (!pfile.has_extension())
          pfile += std::filesystem::path(defaultExtension);

      if (pfile.has_parent_path())
          internal::lastLocationHint = utf8_of(pfile.parent_path());
      file = native(pfile);

      return file;
  }

    std::string SelectFolder(const std::string& title)
    {
      std::string output_folder_name = "";

      output_folder_name = pfd::select_folder(title, internal::lastLocationHint).result();
      if (!output_folder_name.empty())
      {
          internal::lastLocationHint = output_folder_name;
          output_folder_name = native(from_utf8(output_folder_name));
      }
      std::cout << "folder: '" << output_folder_name << "'" << std::endl;

      return output_folder_name;
    }

    void OutOfMemMessage()
    {
        std::cerr << "Adjust paging / swap memory with tips available here : "
                     "https://github.com/MapsHD/HDMapping/tree/main/doc/"
                     "virtual_memory.md "
                  << std::endl;
        [[maybe_unused]] pfd::message message(
            "System is out of memory",
            "System is out memory, make sure that virtual memory is set "
            "correctly, and try again. Application will be terminated"
            "Please follow guidlines available here : "
            "https://github.com/MapsHD/HDMapping/tree/main/doc/"
            "virtual_memory.md",
            pfd::choice::ok, pfd::icon::error);
        message.result();
      }
}