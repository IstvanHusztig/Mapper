#include "file_dialogs.h"
#include <portable-file-dialogs.h>
#include <filesystem>
#include <cassert>
#include <string>

namespace
{
    // The dialogs (portable-file-dialogs) take and give paths in UTF-8, as the rest of dMapper does: UTF-8 is the
    // programs' code page (src/presentation/utf8.manifest), so a path's narrow string is UTF-8 and holds every letter.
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
            f = utf8_of(pfile);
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
      return pfile;
  }

    std::string SelectFolder(const std::string& title)
    {
      std::string output_folder_name = "";

      output_folder_name = pfd::select_folder(title, internal::lastLocationHint).result();
      if (!output_folder_name.empty())
      {
          internal::lastLocationHint = output_folder_name;
          output_folder_name = utf8_of(from_utf8(output_folder_name));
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