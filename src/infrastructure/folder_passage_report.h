#pragma once

// PassageReport for an output folder: each table of the passage stage becomes <folder>/<name>.csv, with the columns
// and the values as the stage gives them (the Python chain's columns, so the same tools read both).

#include "output_ports.h"

#include <filesystem>
#include <string>
#include <vector>

class FolderPassageReport : public PassageReport
{
public:
    explicit FolderPassageReport(std::filesystem::path folder) : folder_(std::move(folder)) {}
    // false (and the name kept in failed()) when the file cannot be written; a table written twice replaces the first
    bool table(const PassageReportTable &table) override;
    const std::vector<std::string> &failed() const { return failed_; }

private:
    std::filesystem::path folder_;
    std::vector<std::string> failed_;
};
