#pragma once

#include <cstddef>
#include <functional>
#include <string>
#include <vector>

#include "tp/thread_pool.hpp"

namespace tp {

// A directed acyclic graph of jobs. A job starts as soon as all of the jobs
// it depends on have finished, so independent branches run in parallel.
//
//   TaskGraph g;
//   auto fetch  = g.add("fetch",  [] { ... });
//   auto decode = g.add("decode", [] { ... });
//   auto merge  = g.add("merge",  [] { ... });
//   g.depends_on(merge, fetch);
//   g.depends_on(merge, decode);
//   g.run(pool);   // fetch and decode in parallel, then merge
//
// If a job throws, the jobs that depend on it (directly or not) are skipped,
// the rest of the graph still runs, and run() rethrows the first exception.
class TaskGraph {
public:
    using NodeId = std::size_t;

    NodeId add(std::string name, std::function<void()> job);

    // `node` will not start before `dependency` has finished.
    void depends_on(NodeId node, NodeId dependency);

    // Throws std::logic_error naming a node on the cycle if the graph has one.
    std::vector<NodeId> topological_order() const;

    void run(ThreadPool& pool);

    const std::string& name(NodeId node) const { return nodes_.at(node).name; }
    std::size_t size() const noexcept { return nodes_.size(); }

    // Per-node result of the last run().
    enum class Status { NotRun, Succeeded, Failed, Skipped };
    Status status(NodeId node) const { return nodes_.at(node).status; }

private:
    struct Node {
        std::string name;
        std::function<void()> job;
        std::vector<NodeId> dependents;
        std::size_t dependency_count = 0;
        Status status = Status::NotRun;
    };

    std::vector<Node> nodes_;
};

}  // namespace tp
