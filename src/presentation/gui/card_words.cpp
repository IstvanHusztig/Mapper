#include "card_words.h"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <optional>

namespace
{
    constexpr double told_m = 0.01; // a smaller move is not worth a sentence

    std::string metres(double value)
    {
        char text[32];
        std::snprintf(text, sizeof(text), "%.2f m", value);
        return text;
    }

    // "a", "a and b", "a, b and c"
    std::string in_a_sentence(const std::vector<std::string> &parts)
    {
        std::string text;
        for (std::size_t k = 0; k < parts.size(); k++)
            text += (k == 0 ? "" : k + 1 == parts.size() ? " and " : ", ") + parts[k];
        return text;
    }

    std::string lower_first(std::string text)
    {
        if (!text.empty())
            text[0] = static_cast<char>(std::tolower(static_cast<unsigned char>(text[0])));
        return text;
    }

    // what is wrong with one part; empty: nothing the run noticed
    std::string problems_of(const CardPart &part)
    {
        std::vector<std::string> problems;
        if (part.bent > 0)
            problems.push_back("the path is bent more than the gyro measured");
        if (part.fast > 0)
            problems.push_back("the path moves faster than a person walks");
        if (part.bias_high > 0)
            problems.push_back("the gyro's error was estimated unusually large");
        if (part.not_held > 0)
            problems.push_back("the scans gave no firm hold, so the position along the walk is less sure");
        return in_a_sentence(problems);
    }

    // two images of one wall that a later stage moved against each other, or left as they were
    std::string moved_apart(const PlaceCard &card, const std::vector<std::string> &names)
    {
        const std::optional<Eigen::Vector3d> &first = card.parts.front().moved;
        std::vector<std::string> moved;
        bool all_known = first.has_value();
        for (std::size_t k = 1; k < card.parts.size(); k++)
        {
            const std::optional<Eigen::Vector3d> &other = card.parts[k].moved;
            all_known &= other.has_value();
            if (!first || !other)
                continue;
            if (const double apart = (*other - *first).norm(); apart >= told_m)
                moved.push_back(lower_first(names[k]) + (moved.empty() ? " was moved " : " ") + metres(apart));
        }
        if (!moved.empty())
            return "After the odometry, " + in_a_sentence(moved) + " against " + lower_first(names.front()) + ".";
        return all_known ? "After the odometry, the passes were not moved against each other." : "";
    }
}

std::vector<CardLine> card_lines(const PlaceCard &card, const std::vector<std::string> &part_names)
{
    std::vector<CardLine> lines;
    const bool named = part_names.size() == card.parts.size();
    for (std::size_t k = 0; k < card.parts.size(); k++)
        if (const std::string problems = problems_of(card.parts[k]); !problems.empty())
            lines.push_back({(named ? part_names[k] : std::string("Here")) + ": " + problems + ".", true});
    if (named && card.parts.size() > 1)
    {
        if (const std::string text = moved_apart(card, part_names); !text.empty())
            lines.push_back({text});
    }
    else if (card.parts.size() == 1 && card.parts.front().largest_m)
    {
        const double most = *card.parts.front().largest_m;
        lines.push_back({most >= told_m ? "After the odometry, this part of the walk was moved by up to " + metres(most) + "." : "After the odometry, this part of the walk was not moved."});
    }
    return lines;
}

bool warns(const std::vector<CardLine> &lines)
{
    return std::any_of(lines.begin(), lines.end(), [](const CardLine &line) { return line.warning; });
}
