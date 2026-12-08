#pragma once

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <queue>
#include <stdexcept>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

#include "tp/task.hpp"

namespace tp {

enum class Priority : std::uint8_t { Low = 0, Normal = 1, High = 2 };

struct PoolStats {
    std::uint64_t submitted = 0;
    std::uint64_t completed = 0;
};

// Fixed-size thread pool with a shared priority queue.
//
// - submit() returns a std::future; an exception thrown by the job is stored
//   in the future and rethrown by future::get().
// - Jobs run highest priority first; equal priorities run in FIFO order.
// - The destructor finishes every queued job, then joins the workers (RAII:
//   no thread outlives the pool).
class ThreadPool {
public:
    explicit ThreadPool(std::size_t thread_count = default_thread_count());
    ~ThreadPool();

    ThreadPool(const ThreadPool&) = delete;
    ThreadPool& operator=(const ThreadPool&) = delete;
    ThreadPool(ThreadPool&&) = delete;
    ThreadPool& operator=(ThreadPool&&) = delete;

    template <typename F, typename... Args>
    auto submit(F&& f, Args&&... args) {
        return submit(Priority::Normal, std::forward<F>(f), std::forward<Args>(args)...);
    }

    template <typename F, typename... Args>
    auto submit(Priority priority, F&& f, Args&&... args)
        -> std::future<std::invoke_result_t<std::decay_t<F>, std::decay_t<Args>...>> {
        using R = std::invoke_result_t<std::decay_t<F>, std::decay_t<Args>...>;
        // Bind the arguments by value now; the job may run after the caller's
        // stack frame is gone.
        std::packaged_task<R()> task(
            [fn = std::forward<F>(f), ... bound = std::forward<Args>(args)]() mutable -> R {
                return std::invoke(std::move(fn), std::move(bound)...);
            });
        std::future<R> future = task.get_future();
        enqueue(priority, Task(std::move(task)));
        return future;
    }

    // Fire-and-forget. An exception escaping the job is caught and counted.
    void post(Task job, Priority priority = Priority::Normal);

    // Blocks until the queue is empty and no job is running.
    void wait_idle();

    // Stops accepting new jobs, runs the ones already queued, joins workers.
    // Safe to call more than once.
    void shutdown();

    std::size_t thread_count() const noexcept { return workers_.size(); }
    std::size_t pending() const;
    PoolStats stats() const;
    std::uint64_t unhandled_exceptions() const noexcept {
        return unhandled_exceptions_.load(std::memory_order_relaxed);
    }

    static std::size_t default_thread_count() noexcept;

private:
    struct Job {
        Priority priority;
        std::uint64_t sequence;
        Task task;
    };

    // std::priority_queue is a max-heap: "less" means "runs later".
    struct RunsLater {
        bool operator()(const Job& a, const Job& b) const noexcept {
            if (a.priority != b.priority) {
                return a.priority < b.priority;
            }
            return a.sequence > b.sequence;
        }
    };

    void enqueue(Priority priority, Task task);
    void worker_loop();

    mutable std::mutex mutex_;
    std::condition_variable work_available_;
    std::condition_variable idle_;
    std::priority_queue<Job, std::vector<Job>, RunsLater> queue_;
    std::vector<std::thread> workers_;
    std::uint64_t next_sequence_ = 0;
    std::size_t active_ = 0;
    bool stopping_ = false;
    PoolStats stats_;
    std::atomic<std::uint64_t> unhandled_exceptions_{0};
};

}  // namespace tp
