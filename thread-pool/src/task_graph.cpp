#include "tp/task_graph.hpp"

#include <condition_variable>
#include <exception>
#include <mutex>
#include <stdexcept>

namespace tp {

TaskGraph::NodeId TaskGraph::add(std::string name, std::function<void()> job) {
    nodes_.push_back(Node{std::move(name), std::move(job), {}, 0, Status::NotRun});
    return nodes_.size() - 1;
}

void TaskGraph::depends_on(NodeId node, NodeId dependency) {
    if (node >= nodes_.size() || dependency >= nodes_.size()) {
        throw std::out_of_range("TaskGraph: unknown node id");
    }
    if (node == dependency) {
        throw std::logic_error("TaskGraph: '" + nodes_[node].name + "' cannot depend on itself");
    }
    nodes_[dependency].dependents.push_back(node);
    ++nodes_[node].dependency_count;
}

// Kahn's algorithm: repeatedly take a node with no unfinished dependencies.
// Nodes left over at the end are on (or behind) a cycle.
std::vector<TaskGraph::NodeId> TaskGraph::topological_order() const {
    std::vector<std::size_t> remaining(nodes_.size());
    std::vector<NodeId> ready;
    for (NodeId id = 0; id < nodes_.size(); ++id) {
        remaining[id] = nodes_[id].dependency_count;
        if (remaining[id] == 0) {
            ready.push_back(id);
        }
    }

    std::vector<NodeId> order;
    order.reserve(nodes_.size());
    while (!ready.empty()) {
        const NodeId id = ready.back();
        ready.pop_back();
        order.push_back(id);
        for (NodeId next : nodes_[id].dependents) {
            if (--remaining[next] == 0) {
                ready.push_back(next);
            }
        }
    }

    if (order.size() != nodes_.size()) {
        for (NodeId id = 0; id < nodes_.size(); ++id) {
            if (remaining[id] != 0) {
                throw std::logic_error("TaskGraph: cycle detected involving '" + nodes_[id].name + "'");
            }
        }
    }
    return order;
}

namespace {

// Shared by every job of one run(); lives on run()'s stack, which outlives
// all jobs because run() waits for the last one.
struct RunState {
    std::mutex mutex;
    std::condition_variable done;
    std::vector<std::size_t> remaining;
    std::vector<bool> poisoned;
    std::size_t finished = 0;
    std::exception_ptr first_error;
};

}  // namespace

void TaskGraph::run(ThreadPool& pool) {
    (void)topological_order();  // validate before starting anything

    RunState state;
    state.remaining.resize(nodes_.size());
    state.poisoned.assign(nodes_.size(), false);
    for (NodeId id = 0; id < nodes_.size(); ++id) {
        state.remaining[id] = nodes_[id].dependency_count;
        nodes_[id].status = Status::NotRun;
    }

    // Called with state.mutex held when `id` has finished (or was skipped).
    // Returns the dependents that are now ready to run.
    auto finish = [this, &state](NodeId id, bool failed, auto& self,
                                 std::vector<NodeId>& to_run) -> void {
        ++state.finished;
        for (NodeId next : nodes_[id].dependents) {
            if (failed) {
                state.poisoned[next] = true;
            }
            if (--state.remaining[next] == 0) {
                if (state.poisoned[next]) {
                    nodes_[next].status = Status::Skipped;
                    self(next, true, self, to_run);
                } else {
                    to_run.push_back(next);
                }
            }
        }
    };

    std::function<void(NodeId)> launch = [&](NodeId id) {
        pool.post(Task([&, id] {
            bool failed = false;
            try {
                nodes_[id].job();
            } catch (...) {
                failed = true;
                std::lock_guard lock(state.mutex);
                if (!state.first_error) {
                    state.first_error = std::current_exception();
                }
            }

            std::vector<NodeId> to_run;
            {
                std::lock_guard lock(state.mutex);
                nodes_[id].status = failed ? Status::Failed : Status::Succeeded;
                finish(id, failed, finish, to_run);
                if (state.finished == nodes_.size()) {
                    // Notify while holding the lock: once run() sees the last
                    // node finished it returns and `state` is destroyed, so
                    // this job must not touch `state` after unlocking.
                    state.done.notify_all();
                    return;
                }
            }
            for (NodeId next : to_run) {
                launch(next);
            }
        }));
    };

    std::vector<NodeId> roots;
    for (NodeId id = 0; id < nodes_.size(); ++id) {
        if (nodes_[id].dependency_count == 0) {
            roots.push_back(id);
        }
    }
    for (NodeId id : roots) {
        launch(id);
    }

    std::unique_lock lock(state.mutex);
    state.done.wait(lock, [&] { return state.finished == nodes_.size(); });
    if (state.first_error) {
        std::rethrow_exception(state.first_error);
    }
}

}  // namespace tp
