#include "folder_passage_report.h"

#include <fstream>

namespace
{
    void write_row(std::ostream &out, const std::vector<std::string> &cells)
    {
        for (std::size_t k = 0; k < cells.size(); k++)
            out << (k ? "," : "") << cells[k];
        out << "\n";
    }
} // namespace

bool FolderPassageReport::table(const PassageReportTable &table)
{
    std::error_code ec;
    std::filesystem::create_directories(folder_, ec);
    std::ofstream out(folder_ / (table.name + ".csv"), std::ios::binary);
    if (out)
    {
        write_row(out, table.columns);
        for (const auto &row : table.rows)
            write_row(out, row);
        out.flush();
    }
    if (!out)
    {
        failed_.push_back(table.name);
        return false;
    }
    return true;
}
