#include <gtest/gtest.h>

#include <array>
#include <atomic>
#include <future>
#include <mutex>
#include <thread>
#include <chrono>
#include <memory>
#include <numeric>
#include <stdexcept>
#include <string>
#include <vector>

#include "tp/scheduler.hpp"
#include "tp/task.hpp"
#include "tp/task_graph.hpp"
#include "tp/thread_pool.hpp"

using namespace std::chrono_literals;
using tp::Priority;
using tp::ThreadPool;

// ---------- Task ----------

TEST(Task, HoldsMoveOnlyCallable) {
    auto value = std::make_unique<int>(41);
    int result = 0;
    tp::Task task([v = std::move(value), &result] { result = *v + 1; });
    tp::Task moved = std::move(task);
    EXPECT_FALSE(static_cast<bool>(task));  // NOLINT(bugprone-use-after-move)
    moved();
    EXPECT_EQ(result, 42);
}

TEST(Task, LargeCallableGoesToHeapAndIsFreed) {
    auto counter = std::make_shared<int>(0);
    {
        std::array<char, 256> big{};
        tp::Task task([big, counter] {
            (void)big;
            ++*counter;
        });
        task();
        EXPECT_EQ(counter.use_count(), 2);
    }
    EXPECT_EQ(counter.use_count(), 1);
    EXPECT_EQ(*counter, 1);
}

// ---------- ThreadPool ----------

TEST(ThreadPool, ReturnsResultsThroughFutures) {
    ThreadPool pool(4);
    std::vector<std::future<int>> futures;
    for (int i = 0; i < 100; ++i) {
        futures.push_back(pool.submit([i] { return i * i; }));
    }
    int sum = 0;
    for (auto& f : futures) {
        sum += f.get();
    }
    EXPECT_EQ(sum, 328'350);
}

TEST(ThreadPool, PassesArgumentsByValue) {
    ThreadPool pool(2);
    std::string text = "abc";
    auto f = pool.submit([](const std::string& s, int n) { return s.size() + static_cast<std::size_t>(n); },
                         text, 3);
    text.clear();  // the job has its own copy
    EXPECT_EQ(f.get(), 6u);
}

TEST(ThreadPool, PropagatesExceptions) {
    ThreadPool pool(2);
    auto f = pool.submit([]() -> int { throw std::runtime_error("boom"); });
    EXPECT_THROW(f.get(), std::runtime_error);
}

TEST(ThreadPool, PostCountsUnhandledExceptions) {
    ThreadPool pool(2);
    pool.post([] { throw std::runtime_error("lost"); });
    pool.wait_idle();
    EXPECT_EQ(pool.unhandled_exceptions(), 1u);
}

TEST(ThreadPool, HigherPriorityRunsFirst) {
    ThreadPool pool(1);
    std::promise<void> gate;
    auto opened = gate.get_future().share();
    pool.post([opened] { opened.wait(); });  // occupy the only worker

    std::mutex m;
    std::vector<std::string> order;
    auto record = [&](std::string name) {
        return [&, name] {
            std::lock_guard lock(m);
            order.push_back(name);
        };
    };
    pool.post(record("low"), Priority::Low);
    pool.post(record("normal-1"), Priority::Normal);
    pool.post(record("high"), Priority::High);
    pool.post(record("normal-2"), Priority::Normal);

    gate.set_value();
    pool.wait_idle();
    EXPECT_EQ(order, (std::vector<std::string>{"high", "normal-1", "normal-2", "low"}));
}

TEST(ThreadPool, ShutdownDrainsQueuedJobs) {
    std::atomic<int> ran{0};
    {
        ThreadPool pool(2);
        for (int i = 0; i < 1000; ++i) {
            pool.post([&ran] { ran.fetch_add(1, std::memory_order_relaxed); });
        }
    }  // destructor waits for all 1000
    EXPECT_EQ(ran.load(), 1000);
}

TEST(ThreadPool, RejectsWorkAfterShutdown) {
    ThreadPool pool(1);
    pool.shutdown();
    EXPECT_THROW(pool.submit([] { return 1; }), std::runtime_error);
    pool.shutdown();  // idempotent
}

TEST(ThreadPool, ManyProducers) {
    ThreadPool pool(4);
    std::atomic<long> total{0};
    std::vector<std::thread> producers;
    for (int p = 0; p < 4; ++p) {
        producers.emplace_back([&] {
            for (int i = 1; i <= 10'000; ++i) {
                pool.post([&total, i] { total.fetch_add(i, std::memory_order_relaxed); });
            }
        });
    }
    for (auto& t : producers) {
        t.join();
    }
    pool.wait_idle();
    EXPECT_EQ(total.load(), 4L * 10'000 * 10'001 / 2);
    EXPECT_EQ(pool.stats().completed, 40'000u);
}

// ---------- Scheduler ----------

TEST(Scheduler, RunsOneShotAfterDelay) {
    ThreadPool pool(2);
    tp::Scheduler scheduler(pool);
    std::promise<std::chrono::steady_clock::time_point> fired;
    const auto start = std::chrono::steady_clock::now();
    scheduler.schedule_after(50ms, [&] { fired.set_value(std::chrono::steady_clock::now()); });
    const auto when = fired.get_future().get();
    EXPECT_GE(when - start, 50ms);
}

TEST(Scheduler, EarlierTimerAddedLaterRunsFirst) {
    ThreadPool pool(1);
    tp::Scheduler scheduler(pool);
    std::mutex m;
    std::vector<int> order;
    std::promise<void> both;
    scheduler.schedule_after(150ms, [&] {
        std::lock_guard lock(m);
        order.push_back(2);
        both.set_value();
    });
    scheduler.schedule_after(30ms, [&] {
        std::lock_guard lock(m);
        order.push_back(1);
    });
    both.get_future().wait();
    EXPECT_EQ(order, (std::vector<int>{1, 2}));
}

TEST(Scheduler, PeriodicJobRepeatsUntilCancelled) {
    ThreadPool pool(2);
    tp::Scheduler scheduler(pool);
    std::atomic<int> ticks{0};
    auto handle = scheduler.schedule_every(10ms, [&] { ticks.fetch_add(1); });
    std::this_thread::sleep_for(120ms);
    handle.cancel();
    pool.wait_idle();
    const int at_cancel = ticks.load();
    EXPECT_GE(at_cancel, 5);
    std::this_thread::sleep_for(50ms);
    EXPECT_EQ(ticks.load(), at_cancel);
}

TEST(Scheduler, CancelledOneShotNeverRuns) {
    ThreadPool pool(1);
    std::atomic<bool> ran{false};
    {
        tp::Scheduler scheduler(pool);
        auto handle = scheduler.schedule_after(30ms, [&] { ran = true; });
        handle.cancel();
        std::this_thread::sleep_for(60ms);
    }
    pool.wait_idle();
    EXPECT_FALSE(ran.load());
}

// ---------- TaskGraph ----------

TEST(TaskGraph, RespectsDependencies) {
    ThreadPool pool(4);
    tp::TaskGraph graph;
    std::mutex m;
    std::vector<std::string> log;
    auto step = [&](std::string name) {
        return [&, name] {
            std::lock_guard lock(m);
            log.push_back(name);
        };
    };
    auto load = graph.add("load", step("load"));
    auto left = graph.add("left", step("left"));
    auto right = graph.add("right", step("right"));
    auto merge = graph.add("merge", step("merge"));
    graph.depends_on(left, load);
    graph.depends_on(right, load);
    graph.depends_on(merge, left);
    graph.depends_on(merge, right);

    graph.run(pool);
    ASSERT_EQ(log.size(), 4u);
    EXPECT_EQ(log.front(), "load");
    EXPECT_EQ(log.back(), "merge");
}

TEST(TaskGraph, IndependentBranchesRunInParallel) {
    ThreadPool pool(4);
    tp::TaskGraph graph;
    for (int i = 0; i < 4; ++i) {
        graph.add("sleep" + std::to_string(i), [] { std::this_thread::sleep_for(100ms); });
    }
    const auto start = std::chrono::steady_clock::now();
    graph.run(pool);
    EXPECT_LT(std::chrono::steady_clock::now() - start, 300ms);  // not 400 ms serially
}

TEST(TaskGraph, DetectsCycles) {
    tp::TaskGraph graph;
    auto a = graph.add("a", [] {});
    auto b = graph.add("b", [] {});
    auto c = graph.add("c", [] {});
    graph.depends_on(b, a);
    graph.depends_on(c, b);
    graph.depends_on(a, c);
    EXPECT_THROW(graph.topological_order(), std::logic_error);
    ThreadPool pool(1);
    EXPECT_THROW(graph.run(pool), std::logic_error);
}

TEST(TaskGraph, FailureSkipsDependentsButNotOthers) {
    ThreadPool pool(2);
    tp::TaskGraph graph;
    std::atomic<bool> unrelated_ran{false};
    auto bad = graph.add("bad", [] { throw std::runtime_error("failed"); });
    auto child = graph.add("child", [] {});
    auto grandchild = graph.add("grandchild", [] {});
    auto unrelated = graph.add("unrelated", [&] { unrelated_ran = true; });
    graph.depends_on(child, bad);
    graph.depends_on(grandchild, child);

    EXPECT_THROW(graph.run(pool), std::runtime_error);
    EXPECT_EQ(graph.status(bad), tp::TaskGraph::Status::Failed);
    EXPECT_EQ(graph.status(child), tp::TaskGraph::Status::Skipped);
    EXPECT_EQ(graph.status(grandchild), tp::TaskGraph::Status::Skipped);
    EXPECT_EQ(graph.status(unrelated), tp::TaskGraph::Status::Succeeded);
    EXPECT_TRUE(unrelated_ran.load());
}
