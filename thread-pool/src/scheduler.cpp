#include "tp/scheduler.hpp"

#include <stdexcept>

namespace tp {

Scheduler::Scheduler(ThreadPool& pool) : pool_(pool), timer_thread_([this] { timer_loop(); }) {}

Scheduler::~Scheduler() {
    {
        std::lock_guard lock(mutex_);
        stopping_ = true;
    }
    changed_.notify_one();
    timer_thread_.join();
}

TimerHandle Scheduler::schedule_after(Clock::duration delay, std::function<void()> job,
                                      Priority priority) {
    return add(Clock::now() + delay, Clock::duration::zero(), std::move(job), priority);
}

TimerHandle Scheduler::schedule_every(Clock::duration period, std::function<void()> job,
                                      Priority priority) {
    if (period <= Clock::duration::zero()) {
        throw std::invalid_argument("Scheduler: period must be positive");
    }
    return add(Clock::now() + period, period, std::move(job), priority);
}

TimerHandle Scheduler::add(Clock::time_point deadline, Clock::duration period,
                           std::function<void()> job, Priority priority) {
    auto cancelled = std::make_shared<std::atomic<bool>>(false);
    bool is_new_earliest = false;
    {
        std::lock_guard lock(mutex_);
        is_new_earliest = timers_.empty() || deadline < timers_.top().deadline;
        timers_.push(Entry{deadline, period, std::move(job), priority, cancelled});
    }
    // Wake the timer thread only if it must now wake up earlier.
    if (is_new_earliest) {
        changed_.notify_one();
    }
    return TimerHandle(std::move(cancelled));
}

void Scheduler::timer_loop() {
    std::unique_lock lock(mutex_);
    while (!stopping_) {
        if (timers_.empty()) {
            changed_.wait(lock, [this] { return stopping_ || !timers_.empty(); });
            continue;
        }
        const auto deadline = timers_.top().deadline;
        if (Clock::now() < deadline) {
            // Wakes on timeout, on a new earlier timer, or on shutdown.
            changed_.wait_until(lock, deadline);
            continue;
        }

        Entry entry = timers_.top();
        timers_.pop();
        if (entry.cancelled->load(std::memory_order_relaxed)) {
            continue;
        }
        if (entry.period > Clock::duration::zero()) {
            Entry next = entry;
            next.deadline += entry.period;
            timers_.push(std::move(next));
        }

        // Submit outside the lock: the pool takes its own lock.
        lock.unlock();
        try {
            pool_.post(Task([job = std::move(entry.job), cancelled = entry.cancelled] {
                           if (!cancelled->load(std::memory_order_relaxed)) {
                               job();
                           }
                       }),
                       entry.priority);
        } catch (const std::runtime_error&) {
            // Pool is shutting down: nothing more can run.
            lock.lock();
            return;
        }
        lock.lock();
    }
}

std::size_t Scheduler::pending() const {
    std::lock_guard lock(mutex_);
    return timers_.size();
}

}  // namespace tp
