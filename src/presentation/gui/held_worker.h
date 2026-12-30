#pragma once
// A thread for long jobs of the window that give way to scan processing (design D42): held, what goes on is stopped and
// done again after release; none starts meanwhile. The export of places and the merge of two clouds share this one rule.
// The owner keeps the jobs and their lock; what is said to need the lock is asked with it held.

#include <atomic>
#include <functional>
#include <mutex>
#include <thread>

class HeldWorker
{
public:
    // mutex: the owner's, over its jobs and this worker's state. has_work: a job waits (asked with the lock held). work:
    // runs on the thread and does one job after the other while next() says so
    HeldWorker(std::mutex &mutex, std::function<bool()> has_work, std::function<void()> work)
        : mutex_(mutex), has_work_(std::move(has_work)), work_(std::move(work)) {}
    HeldWorker(const HeldWorker &) = delete;
    HeldWorker &operator=(const HeldWorker &) = delete;

    // without the lock, on the main thread
    void start();   // unless it runs already (then it takes the new job itself), is held or has nothing to do
    void release(); // goes on after hold
    void close();   // for good: stopped and waited for. The owner calls it before its jobs go
    void wait();    // until it has ended

    // with the lock held
    bool hold(); // doesn't wait; false: it was held already
    bool held() const { return held_; }
    bool running() const { return running_; } // a stopped one too, until it has ended
    void stop() { stop_ = true; }             // the job going on, not the worker
    bool next();                              // on the worker's thread: is there a job to do now; false: it ends

    // the job going on is to stop; read by the job without the lock
    const std::atomic<bool> &stopped() const { return stop_; }

private:
    std::mutex &mutex_;
    std::function<bool()> has_work_;
    std::function<void()> work_;
    std::atomic<bool> stop_{false}; // next() takes it back
    bool held_ = false, closing_ = false, running_ = false;
    std::thread thread_; // the main thread's
};
