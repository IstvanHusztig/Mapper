#include "held_worker.h"

void HeldWorker::start()
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (running_ || held_ || closing_ || !has_work_())
            return; // a worker still stopping takes it up itself
        running_ = true;
    }
    wait(); // the one before has ended
    thread_ = std::thread(work_);
}

bool HeldWorker::hold()
{
    if (held_)
        return false;
    held_ = true;
    stop_ = true;
    return true;
}

void HeldWorker::release()
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!held_)
            return;
        held_ = false;
    }
    start();
}

void HeldWorker::close()
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        closing_ = true;
        stop_ = true;
    }
    wait();
}

void HeldWorker::wait()
{
    if (thread_.joinable())
        thread_.join();
}

bool HeldWorker::next()
{
    running_ = !held_ && !closing_ && has_work_();
    if (running_)
        stop_ = false;
    return running_;
}
