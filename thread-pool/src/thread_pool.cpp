#include "tp/thread_pool.hpp"

#include <algorithm>

namespace tp {

std::size_t ThreadPool::default_thread_count() noexcept {
    return std::max<std::size_t>(1, std::thread::hardware_concurrency());
}

ThreadPool::ThreadPool(std::size_t thread_count) {
    if (thread_count == 0) {
        throw std::invalid_argument("ThreadPool needs at least one thread");
    }
    workers_.reserve(thread_count);
    try {
        for (std::size_t i = 0; i < thread_count; ++i) {
            workers_.emplace_back([this] { worker_loop(); });
        }
    } catch (...) {
        // Thread creation failed part way: stop the threads that did start.
        shutdown();
        throw;
    }
}

ThreadPool::~ThreadPool() { shutdown(); }

void ThreadPool::enqueue(Priority priority, Task task) {
    {
        std::lock_guard lock(mutex_);
        if (stopping_) {
            throw std::runtime_error("ThreadPool: submit after shutdown");
        }
        queue_.push(Job{priority, next_sequence_++, std::move(task)});
        ++stats_.submitted;
    }
    work_available_.notify_one();
}

void ThreadPool::post(Task job, Priority priority) {
    enqueue(priority, Task([this, job = std::move(job)]() mutable {
        try {
            job();
        } catch (...) {
            unhandled_exceptions_.fetch_add(1, std::memory_order_relaxed);
        }
    }));
}

void ThreadPool::worker_loop() {
    while (true) {
        Task task;
        {
            std::unique_lock lock(mutex_);
            work_available_.wait(lock, [this] { return stopping_ || !queue_.empty(); });
            if (queue_.empty()) {
                return;  // stopping and nothing left to drain
            }
            // priority_queue::top() is const; the const_cast lets us move the
            // task out, which is safe because pop() follows immediately.
            task = std::move(const_cast<Job&>(queue_.top()).task);
            queue_.pop();
            ++active_;
        }

        task();  // packaged_task stores exceptions in the future; post() catches its own

        {
            std::lock_guard lock(mutex_);
            --active_;
            ++stats_.completed;
            if (active_ == 0 && queue_.empty()) {
                idle_.notify_all();
            }
        }
    }
}

void ThreadPool::wait_idle() {
    std::unique_lock lock(mutex_);
    idle_.wait(lock, [this] { return active_ == 0 && queue_.empty(); });
}

void ThreadPool::shutdown() {
    {
        std::lock_guard lock(mutex_);
        if (stopping_ && workers_.empty()) {
            return;
        }
        stopping_ = true;
    }
    work_available_.notify_all();
    for (auto& worker : workers_) {
        if (worker.joinable()) {
            worker.join();
        }
    }
    workers_.clear();
}

std::size_t ThreadPool::pending() const {
    std::lock_guard lock(mutex_);
    return queue_.size();
}

PoolStats ThreadPool::stats() const {
    std::lock_guard lock(mutex_);
    return stats_;
}

}  // namespace tp
