#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <queue>
#include <thread>
#include <vector>

#include "tp/thread_pool.hpp"

namespace tp {

// Returned by the scheduler; cancel() stops a pending or periodic job.
class TimerHandle {
public:
    TimerHandle() = default;
    explicit TimerHandle(std::shared_ptr<std::atomic<bool>> cancelled)
        : cancelled_(std::move(cancelled)) {}

    void cancel() const noexcept {
        if (cancelled_) {
            cancelled_->store(true, std::memory_order_relaxed);
        }
    }
    bool cancelled() const noexcept {
        return cancelled_ && cancelled_->load(std::memory_order_relaxed);
    }

private:
    std::shared_ptr<std::atomic<bool>> cancelled_;
};

// Runs jobs after a delay or at a fixed period on a ThreadPool.
//
// One timer thread sleeps until the earliest deadline (condition_variable::
// wait_until), then hands the job to the pool, so a slow job never delays the
// timer. Periodic jobs are scheduled at fixed rate from their first deadline,
// so they do not drift.
class Scheduler {
public:
    using Clock = std::chrono::steady_clock;

    explicit Scheduler(ThreadPool& pool);
    ~Scheduler();

    Scheduler(const Scheduler&) = delete;
    Scheduler& operator=(const Scheduler&) = delete;

    TimerHandle schedule_after(Clock::duration delay, std::function<void()> job,
                               Priority priority = Priority::Normal);

    TimerHandle schedule_every(Clock::duration period, std::function<void()> job,
                               Priority priority = Priority::Normal);

    std::size_t pending() const;

private:
    struct Entry {
        Clock::time_point deadline;
        Clock::duration period;  // zero for one-shot jobs
        std::function<void()> job;
        Priority priority;
        std::shared_ptr<std::atomic<bool>> cancelled;
    };
    struct LaterDeadline {
        bool operator()(const Entry& a, const Entry& b) const noexcept {
            return a.deadline > b.deadline;
        }
    };

    TimerHandle add(Clock::time_point deadline, Clock::duration period,
                    std::function<void()> job, Priority priority);
    void timer_loop();

    ThreadPool& pool_;
    mutable std::mutex mutex_;
    std::condition_variable changed_;
    std::priority_queue<Entry, std::vector<Entry>, LaterDeadline> timers_;
    bool stopping_ = false;
    std::thread timer_thread_;
};

}  // namespace tp
