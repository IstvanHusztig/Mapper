#pragma once

// The log panel (presentation layer): the run's messages, newest last, with a filter by level.

#include "log_buffer.h"
#include "panels.h"

#include <cstdint>
#include <deque>
#include <string_view>
#include <vector>

class LogPanel
{
public:
    // Within an ImGui frame. True if another frame is needed to show the newest message.
    bool draw(const Look &look, const ViewArea &area, const LogBuffer &log);
    // the panel's height at a screen's scale of 1, which the user drags
    float height() const { return height_; }
    void set_height(float height) { height_ = height; }

private:
    // a message's line on the screen
    struct Row
    {
        const LogEntry *entry;
        std::string_view text;
        bool first; // of its message
    };

    void read(const LogBuffer &log);
    // true if the filter changed
    bool header(const Look &look);
    void copy() const;

    float height_ = 170.0f;
    LogFilter filter_ = LogFilter::All;
    std::deque<LogEntry> entries_; // the texts in UTF-8
    std::vector<Row> rows_;        // of the messages that pass the filter
    std::uint64_t next_ = 0, dropped_ = 0;
    bool rows_outdated_ = false;
    bool at_end_ = true; // shows the newest message
    float last_height_ = 0.0f;
};
