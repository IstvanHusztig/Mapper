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
    const std::uint64_t added = *book.add();
    CHECK(added != first);
    CHECK(book.front().id == added);
    CHECK(book.front().type == "Processing");
    CHECK(book.before() == first);
}

TEST_CASE("tab book: the dropdown sets the type of the tab in front only, and only while it is empty")
{
    TabBook book;
    const std::uint64_t first = book.front().id;
    const std::uint64_t second = *book.add();
    CHECK(book.set_type("Results"));
    CHECK(book.front().type == "Results");
    CHECK(book.find(first)->type == "Processing"); // the other tab as it was
    CHECK_FALSE(book.set_type("Spreadsheet"));      // not a type of the table
    CHECK(book.front().type == "Results");
    book.fill(second, "C:/data/lio_result_3", "lio_result_3");
    CHECK_FALSE(book.front().empty());
    CHECK_FALSE(book.set_type("Processing")); // something is in it: close it or add a tab
    CHECK(book.front().type == "Results");
    CHECK(book.front().title == "lio_result_3");
    book.bring_to_front(first);
    book.set_busy(first, true); // a run queued in it, with nothing else picked yet
    CHECK_FALSE(book.set_type("Results"));
}

TEST_CASE("tab book: a type added to the table is offered, chosen and kept per tab with nothing else changed")
{
    TabBook book({"Processing", "Results", "Download"});
    CHECK(book.types().size() == 3);
    const std::uint64_t first = book.front().id;
    CHECK(book.set_type("Download"));
    book.add();
    CHECK(book.set_type("Results"));
    CHECK(book.find(first)->type == "Download");
    CHECK(book.front().type == "Results");
}

TEST_CASE("tab book: the same result is not opened in two tabs")
{
    TabBook book;
    const std::uint64_t a = book.front().id;
    book.set_type("Results");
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
    const std::uint64_t b = *book.add();
    const std::uint64_t c = *book.add();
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
    const std::uint64_t other = *book.add();
    book.bring_to_front(run);
    const std::uint64_t watched = book.add_result_of(run, "Results", "C:/rec/lio_result_1", "lio_result_1");
    CHECK(book.front().id == watched); // the user was watching the run
    CHECK_FALSE(book.front().marked_new);
    REQUIRE(book.tabs().size() == 3);
    CHECK(book.tabs()[1].id == watched); // next to the run's tab
    CHECK(book.tabs()[2].id == other);

    book.bring_to_front(other);
    const std::uint64_t unseen = book.add_result_of(run, "Results", "C:/rec/lio_result_2", "lio_result_2");
    CHECK(book.front().id == other); // the user stays where they were
    CHECK(book.find(unseen)->marked_new);
    book.bring_to_front(unseen);
    CHECK_FALSE(book.find(unseen)->marked_new);

    // a result already open is used, not opened again
    CHECK(book.add_result_of(run, "Results", "C:/rec/lio_result_1", "lio_result_1") == watched);
    CHECK(book.tabs().size() == 4);
}

TEST_CASE("tab book: one tab per type while there is one run and one result (10.6d step 2)")
{
    TabBook book(default_tab_types(), true);
    const std::uint64_t processing = book.front().id;
    const std::optional<std::uint64_t> results = book.add(); // the type no tab has yet
    REQUIRE(results);
    CHECK(book.front().type == "Results");
    CHECK_FALSE(book.add()); // every type has its tab
    CHECK(book.tabs().size() == 2);
    CHECK_FALSE(book.set_type("Processing")); // the other tab has it
    CHECK(book.type_taken("Processing", *results));
    CHECK_FALSE(book.type_taken("Processing", processing));

    // a finished run's result fills the one Results tab, marked new while another tab is in front
    book.fill(*results, "C:/rec/lio_result_1", "lio_result_1");
    CHECK(book.add_result_of(processing, "Results", "C:/rec/lio_result_2", "lio_result_2") == *results);
    CHECK(book.tabs().size() == 2);
    CHECK(book.find(*results)->key == "C:/rec/lio_result_2");
    CHECK(book.front().id == *results); // the user was looking at it: in front, and so not marked
    CHECK_FALSE(book.front().marked_new);
    book.bring_to_front(processing);
    CHECK(book.add_result_of(processing, "Results", "C:/rec/lio_result_3", "lio_result_3") == *results);
    CHECK(book.front().id == *results); // the run's tab was in front: the result comes to the front
    book.close(processing);
    REQUIRE(book.add());
    CHECK(book.front().type == "Processing"); // the type freed by the close
}
