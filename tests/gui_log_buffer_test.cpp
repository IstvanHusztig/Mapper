#include <doctest/doctest.h>

#include "gui_view_model.h"
#include "log_buffer.h"

#include <algorithm>
#include <atomic>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

// The messages behind the GUI's log panel.

TEST_CASE("gui log: order, levels and text are kept; a reader gets only what is new")
{
    LogBuffer log;
    log.write(LogLevel::Info, "one");
    log.write(LogLevel::Warning, "two");
    const LogBuffer::News first = log.read(0);
    REQUIRE(first.entries.size() == 2);
    CHECK(first.entries[0].text == "one");
    CHECK(first.entries[0].level == LogLevel::Info);
    CHECK(first.entries[1].text == "two");
    CHECK(first.entries[1].level == LogLevel::Warning);
    CHECK(log.read(first.next).entries.empty());

    log.write(LogLevel::Error, "three");
    const LogBuffer::News second = log.read(first.next);
    REQUIRE(second.entries.size() == 1);
    CHECK(second.entries[0].text == "three");

    // after a clear the reader's old messages are gone, and it goes on from where it was
    log.clear();
    log.write(LogLevel::Info, "four");
    const LogBuffer::News third = log.read(second.next);
    REQUIRE(third.entries.size() == 1);
    CHECK(third.entries[0].text == "four");
    CHECK(third.first == third.entries[0].sequence);
    CHECK(third.dropped == 0);
}

TEST_CASE("gui log: the 10,001st message drops the first, which is counted")
{
    LogBuffer log;
    for (int k = 0; k < 10000; k++)
        log.write(LogLevel::Info, std::to_string(k));
    CHECK(log.read(0).entries.size() == 10000);
    CHECK(log.read(0).dropped == 0);
    log.write(LogLevel::Info, "10000");
    const LogBuffer::News news = log.read(0);
    REQUIRE(news.entries.size() == 10000);
    CHECK(news.dropped == 1);
    CHECK(news.first == 1);
    CHECK(news.entries.front().text == "1");
    CHECK(news.entries.back().text == "10000");
    log.clear();
    CHECK(log.read(0).dropped == 0);
}

TEST_CASE("gui log: messages from several threads stay whole, each thread's in its order")
{
    LogBuffer log;
    std::vector<std::thread> threads;
    for (int t = 0; t < 4; t++)
        threads.emplace_back([&log, t] {
            for (int k = 0; k < 500; k++)
                log_info(log) << "thread " << t << " message " << k;
        });
    for (std::thread &thread : threads)
        thread.join();
    const LogBuffer::News news = log.read(0);
    REQUIRE(news.entries.size() == 2000);
    int next[4] = {0, 0, 0, 0};
    for (const LogEntry &entry : news.entries)
    {
        int t = -1, k = -1;
        std::string word;
        std::istringstream(entry.text) >> word >> t >> word >> k;
        REQUIRE(t >= 0);
        REQUIRE(t < 4);
        REQUIRE(k == next[t]++);
    }
}

TEST_CASE("gui log: the filters, and a message as one line")
{
    const LogLevel levels[] = {LogLevel::Debug, LogLevel::Info, LogLevel::Warning, LogLevel::Error};
    const auto passed = [&](LogFilter filter) {
        std::vector<LogLevel> out;
        std::copy_if(std::begin(levels), std::end(levels), std::back_inserter(out), [&](LogLevel level) { return passes(filter, level); });
        return out;
    };
    CHECK(passed(LogFilter::All).size() == 4);
    CHECK(passed(LogFilter::Information) == std::vector<LogLevel>{LogLevel::Debug, LogLevel::Info});
    CHECK(passed(LogFilter::Warnings) == std::vector<LogLevel>{LogLevel::Warning});
    CHECK(passed(LogFilter::Errors) == std::vector<LogLevel>{LogLevel::Error});

    LogEntry entry;
    entry.time = std::chrono::system_clock::now();
    entry.level = LogLevel::Warning;
    entry.text = "first\r\nsecond";
    CHECK(one_line(entry) == time_of_day(entry.time) + " WARNING first second");
    entry.level = LogLevel::Info;
    CHECK(one_line(entry) == time_of_day(entry.time) + " first second");
}

TEST_CASE("gui log: the view-model's messages go to the console and to the log, which a new run starts afresh")
{
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "lo_gui_log_buffer_test";
    std::filesystem::create_directories(folder);
    // refused: the passage fit without the loop closure
    std::ofstream(folder / "refused.toml") << "[passage_fit]\nuse_passage_fit = true\n";

    std::ostringstream console;
    std::atomic<int> changes{0};
    {
        struct Redirect
        {
            std::streambuf *out, *err;
            explicit Redirect(std::streambuf *to) : out(std::cout.rdbuf(to)), err(std::cerr.rdbuf(to)) {}
            ~Redirect()
            {
                std::cout.rdbuf(out);
                std::cerr.rdbuf(err);
            }
        } redirect(console.rdbuf());
        GuiViewModel model([&changes] { changes++; });
        REQUIRE(model.load_parameters((folder / "refused.toml").string()));
        REQUIRE(model.pick_recording(folder.string()));
        REQUIRE_FALSE(model.start_run());
        CHECK(changes.load() > 0);

        const LogBuffer::News news = model.log_buffer().read(0);
        const auto errors = std::count_if(news.entries.begin(), news.entries.end(), [](const LogEntry &e) { return e.level == LogLevel::Error; });
        CHECK(errors > 0);
        for (const LogEntry &entry : news.entries)
        {
            CHECK(entry.text.find("Parameters loaded") == std::string::npos); // from before the run
            CHECK(console.str().find(entry.text) != std::string::npos);
        }
        CHECK(console.str().find("Parameters loaded") != std::string::npos);
    }
    std::filesystem::remove_all(folder);
}
