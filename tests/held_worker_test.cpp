// The rule for what gives way to scan processing (src/presentation/gui/held_worker.h), on a list of numbered jobs. A job
// runs until the test lets it end or the worker stops it.
#include <doctest/doctest.h>

#include "held_worker.h"

#include <chrono>
#include <deque>
#include <vector>

namespace
{
    struct Jobs
    {
        std::mutex mutex;
        std::deque<int> asked;
        std::vector<int> begun, done;
        std::atomic<int> beginnings{0};
        std::atomic<bool> may_end{false};
        HeldWorker worker{mutex, [this] { return !asked.empty(); }, [this] { work(); }};

        ~Jobs() { worker.close(); }

        void work()
        {
            for (int job = 0; take(job);)
            {
                beginnings++;
                while (!may_end && !worker.stopped())
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                std::lock_guard<std::mutex> lock(mutex);
                if (worker.stopped())
                    asked.push_front(job);
                else
                    done.push_back(job);
            }
        }
        bool take(int &job)
        {
            std::lock_guard<std::mutex> lock(mutex);
            if (!worker.next())
                return false;
            job = asked.front();
            asked.pop_front();
            begun.push_back(job);
            return true;
        }
        void ask(int job)
        {
            {
                std::lock_guard<std::mutex> lock(mutex);
                asked.push_back(job);
            }
            worker.start();
        }
        bool hold()
        {
            std::lock_guard<std::mutex> lock(mutex);
            return worker.hold();
        }
        bool running()
        {
            std::lock_guard<std::mutex> lock(mutex);
            return worker.running();
        }
        // until this many jobs have begun; false: not within 10 s
        bool wait_for_beginnings(int count) const
        {
            for (int k = 0; k < 10000 && beginnings < count; k++)
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            return beginnings >= count;
        }
    };
}

TEST_CASE("held worker: jobs are done one after the other, and it ends when none is left")
{
    Jobs jobs;
    jobs.may_end = true;
    jobs.ask(1);
    jobs.ask(2);
    jobs.worker.wait();
    jobs.ask(3); // after it may have ended
    jobs.worker.wait();
    CHECK(jobs.done == std::vector<int>{1, 2, 3});
    CHECK_FALSE(jobs.running());
}

TEST_CASE("held worker: held, the job going on stops and is done again after release; one asked meanwhile waits")
{
    Jobs jobs;
    jobs.ask(1);
    REQUIRE(jobs.wait_for_beginnings(1));
    CHECK(jobs.hold());
    CHECK_FALSE(jobs.hold()); // it is already
    jobs.worker.wait();       // it stops by itself
    jobs.ask(2);
    jobs.may_end = true;
    CHECK_FALSE(jobs.running());
    CHECK(jobs.done.empty());
    jobs.worker.release();
    jobs.worker.wait();
    CHECK(jobs.begun == std::vector<int>{1, 1, 2});
    CHECK(jobs.done == std::vector<int>{1, 2});
}

TEST_CASE("held worker: closed while a job goes on, it stops the job and waits for its thread")
{
    Jobs jobs;
    jobs.ask(1);
    REQUIRE(jobs.wait_for_beginnings(1));
    jobs.worker.close();
    CHECK_FALSE(jobs.running());
    CHECK(jobs.asked == std::deque<int>{1}); // not done, still there to be named
    CHECK(jobs.done.empty());
}

TEST_CASE("held worker: closed, it stops, waits for its thread and starts nothing any more, released or asked")
{
    Jobs jobs;
    jobs.ask(1);
    REQUIRE(jobs.wait_for_beginnings(1));
    CHECK(jobs.hold());
    jobs.worker.close();
    CHECK_FALSE(jobs.running());
    jobs.may_end = true;
    jobs.worker.release();
    jobs.ask(2);
    jobs.worker.wait();
    CHECK(jobs.begun == std::vector<int>{1});
    CHECK(jobs.done.empty());
}
