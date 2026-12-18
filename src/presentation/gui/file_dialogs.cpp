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
        try
        {
            const std::u8string text = path.u8string();
            return std::string(text.begin(), text.end());
        }
        catch (const std::exception &)
        {
            return {}; // a name Windows allows but UTF-8 can't hold (an unpaired surrogate): as if nothing was picked
        }
    }

#ifdef _WIN32
    // whether the code page holds every letter of this text
    bool in_code_page(const std::wstring &text)
    {
        if (text.empty())
            return true;
        BOOL lost = FALSE;
        const int n = WideCharToMultiByte(CP_ACP, WC_NO_BEST_FIT_CHARS, text.c_str(), static_cast<int>(text.size()), nullptr, 0, nullptr, &lost);
        return n > 0 && !lost;
    }

    // the path with each part the code page can't hold replaced by Windows' short name for it (erdő: ERD~1); empty
    // when a part has none
    std::filesystem::path with_short_names(const std::filesystem::path &path)
    {
        std::filesystem::path out = path.root_path();
        for (const std::filesystem::path &part : path.relative_path())
        {
            if (in_code_page(part.wstring()))
            {
                out /= part;
                continue;
            }
            WIN32_FIND_DATAW found;
            const HANDLE h = FindFirstFileW((out / part).wstring().c_str(), &found);
            if (h == INVALID_HANDLE_VALUE)
                return {};
            FindClose(h);
            if (found.cAlternateFileName[0] == L'\0')
                return {};
            out /= std::filesystem::path(found.cAlternateFileName);
        }
        return out;
    }
#endif

    // A letter outside the code page (the user's folder erdő, 2026-12-15: ő is not in 1252): that part of the path
    // is replaced by Windows' short name for it (ERD~1), plain ASCII; GetShortPathName keeps a part that is already
    // short enough, so each part is looked up. Without a short name (switched off on the drive) the path stays UTF-8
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
        const std::filesystem::path shortened = with_short_names(path);
        if (!shortened.empty())
            try
            {
                return shortened.string();
            }
            catch (const std::exception &)
            {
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

  std::filesystem::path SaveFileDialog(const std::string& title, const std::vector<std::string>& filter, const std::string& defaultExtension, const std::string& defaultFileName)
  {
      std::string file;
      static std::shared_ptr<pfd::save_file> save_file;

      // build default path (directory + suggested filename)
      std::string defaultPath = internal::lastLocationHint;
      if (!defaultFileName.empty()) {
          defaultPath = utf8_of(from_utf8(internal::lastLocationHint) / from_utf8(defaultFileName));
      }

      file = pfd::save_file(title, defaultPath, filter).result();

      if (file.empty())
          return {};

      std::filesystem::path pfile = from_utf8(file);
      if (!pfile.has_extension())
          pfile += std::filesystem::path(defaultExtension);

      if (pfile.has_parent_path())
          internal::lastLocationHint = utf8_of(pfile.parent_path());
      return pfile; // not native(): a new file has no short name yet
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