#include "log_panel.h"

#include <algorithm>
#include <cstdio>

void LogPanel::read(const LogBuffer &log)
{
    LogBuffer::News news = log.read(next_);
    next_ = news.next;
    dropped_ = news.dropped;
    while (!entries_.empty() && entries_.front().sequence < news.first)
    {
        entries_.pop_front();
        rows_outdated_ = true;
    }
    for (LogEntry &entry : news.entries)
    {
        entry.text = utf8(entry.text);
        entries_.push_back(std::move(entry));
        rows_outdated_ = true;
    }
}

bool LogPanel::header(const Look &look)
{
    bool changed = false;
    heading(look.theme, look.fonts, "LOG");
    ImGui::SameLine(0.0f, px(14.0f));
    ImGui::PushFont(look.fonts.text, small_text_size);
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(px(8.0f), px(2.0f)));
    const struct
    {
        const char *label;
        LogFilter filter;
    } filters[] = {{"All", LogFilter::All}, {"Information", LogFilter::Information}, {"Warnings", LogFilter::Warnings}, {"Errors", LogFilter::Errors}};
    for (const auto &f : filters)
    {
        if (toggle_button(look.theme, f.label, filter_ == f.filter) && filter_ != f.filter)
        {
            filter_ = f.filter;
            changed = true;
        }
        ImGui::SameLine();
    }
    if (dropped_ > 0)
    {
        ImGui::TextColored(vec4(look.theme.muted), "%llu older messages dropped", static_cast<unsigned long long>(dropped_));
        ImGui::SameLine();
    }
    const float space = ImGui::GetContentRegionAvail().x - ImGui::CalcTextSize("Copy").x - 2.0f * ImGui::GetStyle().FramePadding.x;
    if (space > 0.0f)
        ImGui::SetCursorPosX(ImGui::GetCursorPosX() + space);
    if (ImGui::Button("Copy"))
        copy();
    tooltip("Copy the shown messages to the clipboard");
    ImGui::PopStyleVar();
    ImGui::PopFont();
    return changed;
}

void LogPanel::copy() const
{
    std::string text;
    for (const LogEntry &entry : entries_)
        if (passes(filter_, entry.level))
            text += one_line(entry) + "\n";
    ImGui::SetClipboardText(text.c_str());
}

bool LogPanel::draw(const Look &look, const ViewArea &area, const LogBuffer &log)
{
    const Theme &t = look.theme;
    read(log);

    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(px(12.0f), px(8.0f)));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowMinSize, ImVec2(1.0f, 1.0f));
    begin_panel("Log", area, t.panel);
    ImGui::PopStyleVar(2);

    // the upper edge sets the height
    const ImVec2 start = ImGui::GetCursorPos();
    ImGui::SetCursorPos(ImVec2(0.0f, 0.0f));
    ImGui::InvisibleButton("edge", ImVec2(area.width, px(5.0f)));
    const bool held = ImGui::IsItemActive();
    if (held || ImGui::IsItemHovered())
        ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeNS);
    if (held)
        // from where the panel's lower edge is, so the edge stays at the mouse
        height_ = std::clamp((area.y + area.height - ImGui::GetMousePos().y) / px(1.0f), 80.0f, 600.0f);
    ImGui::GetWindowDrawList()->AddLine(ImVec2(area.x, area.y), ImVec2(area.x + area.width, area.y), u32(held ? t.accent : t.border));
    ImGui::SetCursorPos(start);

    const bool filtered = header(look);
    const bool resized = area.height != last_height_;
    last_height_ = area.height;
    rows_outdated_ |= filtered;
    const bool changed = rows_outdated_ || resized;
    if (rows_outdated_)
    {
        rows_.clear();
        for (const LogEntry &entry : entries_)
        {
            if (!passes(filter_, entry.level))
                continue;
            const std::string_view text = entry.text;
            for (std::size_t begin = 0; begin <= text.size();)
            {
                const std::size_t end = std::min(text.find('\n', begin), text.size());
                rows_.push_back({&entry, text.substr(begin, end - begin), begin == 0});
                begin = end + 1;
            }
        }
        rows_outdated_ = false;
    }

    ImGui::BeginChild("messages", ImVec2(0.0f, 0.0f), ImGuiChildFlags_None, ImGuiWindowFlags_NoBackground | ImGuiWindowFlags_HorizontalScrollbar);
    // Scrolled up by the user, or back to the end? (The maximum is the last frame's, so without the messages that came
    // since.) Another height or filter moves the end, not the user.
    if (filtered)
        at_end_ = true;
    else if (!resized)
        // within a few lines: a scroll bar that appears takes one
        at_end_ = ImGui::GetScrollY() >= ImGui::GetScrollMaxY() - 3.0f * ImGui::GetTextLineHeight();
    ImGui::PushFont(look.fonts.mono, small_text_size - 1.5f);
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(ImGui::GetStyle().ItemSpacing.x, px(1.0f)));
    const float left = ImGui::GetCursorPosX(), letter = ImGui::CalcTextSize("0").x;
    ImGuiListClipper clipper;
    clipper.Begin(static_cast<int>(rows_.size()), ImGui::GetTextLineHeightWithSpacing());
    while (clipper.Step())
        for (int k = clipper.DisplayStart; k < clipper.DisplayEnd; k++)
        {
            const Row &row = rows_[static_cast<std::size_t>(k)];
            const LogLevel level = row.entry->level;
            const Colour &colour = level == LogLevel::Error ? t.error : level == LogLevel::Warning ? t.warning : t.muted;
            if (row.first)
            {
                ImGui::TextColored(vec4(t.muted), "%s", time_of_day(row.entry->time).c_str());
                ImGui::SameLine(left + 10.0f * letter);
                ImGui::TextColored(vec4(colour), "%s", level_name(level));
                ImGui::SameLine(left + 19.0f * letter);
            }
            else
                ImGui::SetCursorPosX(left + 19.0f * letter);
            ImGui::PushStyleColor(ImGuiCol_Text, vec4(level == LogLevel::Debug ? t.muted : t.text));
            ImGui::TextUnformatted(row.text.data(), row.text.data() + row.text.size());
            ImGui::PopStyleColor();
        }
    ImGui::PopStyleVar();
    ImGui::PopFont();
    if (at_end_)
        ImGui::SetScrollY(1e9f); // as far as it goes, once the next frame knows how far
    ImGui::EndChild();
    ImGui::End();
    return (at_end_ && changed) || held;
}
