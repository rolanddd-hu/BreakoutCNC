#pragma once
// Checks in real time on a computer that does not keep up. The emulated boards run on while the application waits for its
// turn, as real ones do: on a busy CI machine a thread can sleep 100 ms longer than it asked for, which is more than the
// motion a board has queued. Such a check says nothing about the program then, and is made again.
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <thread>

// Measures how late the computer wakes threads that sleep for 5 ms, and for 25 ms like the controller: some systems wake a
// thread the later the longer it sleeps. Several: a delay can hit one alone
class HostWatch {
public:
    static constexpr int kHeldUpMs = 35; // The controller ticks every 25 ms and keeps 75 ms queued
    HostWatch() {
        for (size_t i = 0; i < threads_.size(); ++i) threads_[i] = std::thread([this, i] {
            const std::chrono::milliseconds sleep(i % 2 ? 25 : 5);
            auto last = std::chrono::steady_clock::now();
            while (!stop_) {
                std::this_thread::sleep_for(sleep);
                const auto now = std::chrono::steady_clock::now();
                const auto ms = static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(now - last - sleep).count());
                longest_ms_[i] = std::max(longest_ms_[i].load(), ms);
                last = now;
            }
        });
    }
    ~HostWatch() {
        stop_ = true;
        for (auto& t : threads_) t.join();
    }
    HostWatch(const HostWatch&) = delete;
    HostWatch& operator=(const HostWatch&) = delete;
    int longestMs() const {
        int ms = 0;
        for (const auto& l : longest_ms_) ms = std::max(ms, l.load());
        return ms;
    }
    bool heldUp() const { return longestMs() > kHeldUpMs; }
    void restart() {
        for (auto& l : longest_ms_) l = 0;
    }
private:
    std::atomic<bool> stop_{false};
    std::array<std::atomic<int>, 4> longest_ms_{};
    std::array<std::thread, 4>      threads_;
};

// Runs `body`, which counts its checks in `checks` and `failures`. Failures count at once when the computer kept up, else
// the body is run again, ten times at most: a fault of the program fails every time.
template <typename Counter, typename Body>
void whileHostKeepsUp(Counter& checks, Counter& failures, const Body& body) {
    constexpr int kTries = 10;
    for (int i = 1;; ++i) {
        const int checks_before = checks, failures_before = failures;
        HostWatch watch;
        body();
        const int held = watch.longestMs();
        if (failures == failures_before || held <= HostWatch::kHeldUpMs || i == kTries) {
            if (failures != failures_before) std::printf("  (longest wait for the computer: %d ms, run %d)\n", held, i);
            return;
        }
        std::printf("  The computer held the test up for %d ms: the last %d failed checks do not count, once more\n", held, int(failures) - failures_before);
        checks = checks_before;
        failures = failures_before;
    }
}
