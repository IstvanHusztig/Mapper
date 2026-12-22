#pragma once

// One reader at a time (design D38): the marked sections of all Results tabs are read one after the other, so each is
// measured against the memory the one before really left.

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>

class ReadTurn
{
public:
    // waits for the turn and gives it back at its end; got() is false when cancelled while waiting
    class Hold
    {
    public:
        Hold(ReadTurn &turn, const std::atomic<bool> &cancel) : turn_(turn)
        {
            std::unique_lock<std::mutex> lock(turn_.mutex_);
            while (turn_.taken_ && !cancel.load())
                turn_.free_.wait_for(lock, std::chrono::milliseconds(50)); // cancel doesn't notify
            got_ = !turn_.taken_;
            turn_.taken_ = true;
        }
        ~Hold()
        {
            if (!got_)
                return;
            {
                std::lock_guard<std::mutex> lock(turn_.mutex_);
                turn_.taken_ = false;
            }
            turn_.free_.notify_one();
        }
        Hold(const Hold &) = delete;
        Hold &operator=(const Hold &) = delete;
        bool got() const { return got_; }

    private:
        ReadTurn &turn_;
        bool got_ = false;
    };

private:
    std::mutex mutex_;
    std::condition_variable free_;
    bool taken_ = false;
};
