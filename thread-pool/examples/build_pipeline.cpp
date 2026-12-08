// Simulates a small build/integration pipeline with the TaskGraph:
// compile modules in parallel, link them, then run test suites in parallel,
// while a periodic job reports progress.

#include <atomic>
#include <chrono>
#include <cstdio>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include "tp/scheduler.hpp"
#include "tp/task_graph.hpp"
#include "tp/thread_pool.hpp"

using namespace std::chrono_literals;

int main() {
    tp::ThreadPool pool(4);
    tp::Scheduler scheduler(pool);
    tp::TaskGraph graph;
    std::atomic<int> finished{0};

    auto work = [&finished](std::string name, std::chrono::milliseconds cost) {
        return [&finished, name, cost] {
            std::this_thread::sleep_for(cost);
            std::printf("  done: %s\n", name.c_str());
            finished.fetch_add(1);
        };
    };

    const std::vector<std::string> modules = {"perception", "planning", "control", "maps"};
    std::vector<tp::TaskGraph::NodeId> compiled;
    for (const auto& module : modules) {
        compiled.push_back(graph.add("compile " + module, work("compile " + module, 120ms)));
    }
    auto link = graph.add("link", work("link", 80ms));
    for (auto id : compiled) {
        graph.depends_on(link, id);
    }
    for (const auto& suite : {"unit tests", "integration tests", "simulation tests"}) {
        auto tests = graph.add(suite, work(suite, 100ms));
        graph.depends_on(tests, link);
    }

    auto progress = scheduler.schedule_every(100ms, [&] {
        std::printf("[progress] %d/%zu steps\n", finished.load(), graph.size());
    });

    const auto start = std::chrono::steady_clock::now();
    graph.run(pool);
    progress.cancel();
    const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - start);

    std::printf("pipeline finished in %lld ms (sequential would take %d ms)\n",
                static_cast<long long>(elapsed.count()), 4 * 120 + 80 + 3 * 100);
    return 0;
}
