#include "loop_closure_summary_json.h"

#include <fstream>

nlohmann::json loop_closure_summary_to_json(const LoopClosureSummary &summary)
{
    nlohmann::json edges = nlohmann::json::array();
    for (const LoopClosureLink &e : summary.edges)
        edges.push_back({{"segment_i", e.segment_i}, {"segment_j", e.segment_j}, {"cross_floor", e.cross_floor}});
    nlohmann::json block = {{"outcome", summary.outcome}, {"edges", edges}};
    if (summary.held_level) // absent: not levelled, as in every result before 2027-01-02
        block["held_level"] = true;
    return block;
}

std::optional<LoopClosureSummary> read_loop_closure_summary(const std::filesystem::path &results_file, std::string &why)
{
    try
    {
        std::ifstream in(results_file);
        const nlohmann::json results = nlohmann::json::parse(in);
        if (!results.contains("loop_closure"))
            return std::nullopt;
        const nlohmann::json &block = results.at("loop_closure");
        LoopClosureSummary summary;
        summary.outcome = block.at("outcome").get<std::string>();
        summary.held_level = block.value("held_level", false);
        for (const nlohmann::json &e : block.at("edges"))
            summary.edges.push_back({e.at("segment_i").get<int>(), e.at("segment_j").get<int>(), e.at("cross_floor").get<bool>()});
        return summary;
    }
    catch (const std::exception &e)
    {
        why = results_file.filename().string() + ": " + e.what();
        return std::nullopt;
    }
}
