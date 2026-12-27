#pragma once

// Keeps the PC from going to sleep by itself; its screen may still turn off. The lid, the sleep button and an empty battery
// put it to sleep all the same. Tests: tests/keep_awake_test.cpp.

class KeepAwake
{
public:
    KeepAwake() = default;
    ~KeepAwake() { set(false); }
    KeepAwake(const KeepAwake &) = delete;
    KeepAwake &operator=(const KeepAwake &) = delete;

    // Always from the same thread: Windows keeps the request per thread. False if the system refused it. Switched off, the
    // time without use that Windows waits for before it sleeps begins anew.
    bool set(bool on);
    bool on() const { return on_; }

private:
    bool on_ = false;
};
