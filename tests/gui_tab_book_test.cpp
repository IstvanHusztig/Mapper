// The window's tabs (per-term-probes 10.6d, design D38): the order, the tab in front, "+", the type of an empty tab,
// closing, and where a finished run's result goes.

#include <doctest/doctest.h>

#include "tab_book.h"

TEST_CASE("tab book: the window starts with one Processing tab, and + adds another in front")
{
    TabBook book;
    REQUIRE(book.tabs().size() == 1);
    CHECK(book.front().type == "Processing");
    CHECK(book.front().empty());
    CHECK_FALSE(book.before());
    const std::uint64_t first = book.front().id;
    const std::uint64_t added = book.add();
    CHECK(added != first);
    CHECK(book.front().id == added);
    CHECK(book.front().type == "Processing");
    CHECK(book.before() == first);
}

TEST_CASE("tab book: + adds a tab of the type chosen in the dropdown; an empty tab in front changes to it, a filled one keeps its type")
{
    TabBook book;
    const std::uint64_t first = book.front().id;
    CHECK(book.chosen_type() == "Processing");
    book.fill(first, "C:/data/walk", "walk");
    CHECK(book.choose_type("Results"));
    CHECK(book.front().type == "Processing"); // something is in it: its type stays
    CHECK(book.chosen_type() == "Results");
    const std::uint64_t second = book.add();
    CHECK(book.front().id == second);
    CHECK(book.front().type == "Results");
    const std::uint64_t third = book.add(); // as many of a type as asked for
    CHECK(book.front().type == "Results");
    CHECK(third != second);
    CHECK(book.choose_type("Processing")); // the tab in front is empty: it changes too
    CHECK(book.front().type == "Processing");
    CHECK(book.front().title == "Processing");
    CHECK_FALSE(book.choose_type("Spreadsheet")); // not a type of the table
    CHECK(book.chosen_type() == "Processing");
    book.bring_to_front(second);
    CHECK(book.chosen_type() == "Results"); // the dropdown shows the tab in front's
    book.set_busy(second, true);            // a run queued in it, with nothing else picked yet
    CHECK(book.choose_type("Processing"));
    CHECK(book.front().type == "Results");
}

TEST_CASE("tab book: a type added to the table is offered, chosen and kept per tab with nothing else changed")
{
    TabBook book({"Processing", "Results", "Download"});
    CHECK(book.types().size() == 3);
    const std::uint64_t first = book.front().id;
    CHECK(book.choose_type("Download"));
    book.add();
    CHECK(book.front().type == "Download");
    CHECK(book.choose_type("Results"));
    CHECK(book.find(first)->type == "Download");
    CHECK(book.front().type == "Results");
}

TEST_CASE("tab book: the same result is not opened in two tabs")
{
    TabBook book;
    const std::uint64_t a = book.front().id;
    book.choose_type("Results");
    book.fill(a, "C:/data/lio_result_3", "lio_result_3");
    book.add();
    REQUIRE(book.find("Results", "C:/data/lio_result_3"));
    CHECK(book.find("Results", "C:/data/lio_result_3")->id == a);
    CHECK_FALSE(book.find("Results", "C:/data/lio_result_4"));
    CHECK_FALSE(book.find("Processing", "C:/data/lio_result_3"));
    CHECK_FALSE(book.find("Results", "")); // an empty tab holds nothing
}

TEST_CASE("tab book: closing brings back the tab in front before; a busy tab stays; the last leaves a Processing tab")
{
    TabBook book;
    const std::uint64_t a = book.front().id;
    const std::uint64_t b = book.add();
    const std::uint64_t c = book.add();
    book.bring_to_front(a);
    book.bring_to_front(c); // seen: b, a, c
    CHECK(book.close(c));
    CHECK(book.front().id == a); // the one in front before, not the neighbour b
    CHECK(book.close(b));        // not in front: the front stays
    CHECK(book.front().id == a);
    book.set_busy(a, true);
    CHECK_FALSE(book.close(a)); // a run going or queued in it
    book.set_busy(a, false);
    CHECK(book.close(a));
    REQUIRE(book.tabs().size() == 1);
    CHECK(book.front().type == "Processing");
    CHECK(book.front().empty());
    CHECK(book.front().id != a); // numbers are never reused
    CHECK_FALSE(book.close(12345));
}

TEST_CASE("tab book: a finished run's result gets its own tab beside the run's, in front only when the run was watched")
{
    TabBook book;
    const std::uint64_t run = book.front().id;
    const std::uint64_t other = book.add();
    book.bring_to_front(run);
    const std::uint64_t watched = book.add_result_of(run, "Results", "C:/rec/lio_result_1", "lio_result_1");
    CHECK(book.front().id == run); // not before it can be looked at
    CHECK(book.find(watched)->marked_new);
    CHECK(book.result_ready(run, watched));
    CHECK(book.front().id == watched); // the user was watching the run
    CHECK_FALSE(book.front().marked_new);
    REQUIRE(book.tabs().size() == 3);
    CHECK(book.tabs()[1].id == watched); // next to the run's tab
    CHECK(book.tabs()[2].id == other);

    book.bring_to_front(other);
    const std::uint64_t unseen = book.add_result_of(run, "Results", "C:/rec/lio_result_2", "lio_result_2");
    CHECK_FALSE(book.result_ready(run, unseen));
    CHECK(book.front().id == other); // the user stays where they were
    CHECK(book.find(unseen)->marked_new);
    book.bring_to_front(unseen);
    CHECK_FALSE(book.find(unseen)->marked_new);

    // a result already open is used, not opened again
    CHECK(book.add_result_of(run, "Results", "C:/rec/lio_result_1", "lio_result_1") == watched);
    CHECK(book.tabs().size() == 4);
}

TEST_CASE("tab book: a tab's name is its type and what it holds; the type alone while it is empty")
{
    TabBook book;
    const std::uint64_t run = book.front().id;
    book.fill(run, "C:/data/MyPointcloud", "MyPointcloud");
    CHECK(book.front().title == "Processing-MyPointcloud");
    const std::uint64_t result = book.add_result_of(run, "Results", "C:/data/MyPointcloud/lio_result_0", "lio_result_0");
    CHECK(book.find(result)->title == "Results-lio_result_0");
    book.fill(run, "", "");
    CHECK(book.front().title == "Processing");
}

TEST_CASE("tab book: there is one Downloader tab: asked for again, by + or in the dropdown, it comes to the front")
{
    TabBook book;
    const std::uint64_t first = book.front().id;
    book.fill(first, "C:/data/walk", "walk");
    CHECK_FALSE(book.has(downloader_tab_type));
    CHECK(book.choose_type(downloader_tab_type));
    const std::uint64_t downloader = book.add();
    CHECK(book.has(downloader_tab_type));
    book.bring_to_front(first);
    book.choose_type(downloader_tab_type);
    CHECK(book.front().id == downloader);
    CHECK(book.add() == downloader);
    CHECK(book.tabs().size() == 2);
}

TEST_CASE("tab book: a tab opened behind is marked new and leaves the one in front")
{
    TabBook book;
    const std::uint64_t first = book.front().id;
    const std::uint64_t behind = book.add_behind("Processing", "C:/data/cave", "cave");
    CHECK(book.front().id == first);
    CHECK(book.find(behind)->marked_new);
    CHECK(book.find(behind)->title == "Processing-cave");
}
