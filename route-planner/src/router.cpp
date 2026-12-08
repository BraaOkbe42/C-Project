#include "rp/router.hpp"

#include <algorithm>
#include <queue>
#include <stdexcept>
#include <utility>

namespace rp {

Router::Router(const RoadGraph& graph) : graph_(graph) {
    if (!graph.finalized()) {
        throw std::logic_error("Router: graph must be finalized");
    }
    cost_.assign(graph.node_count(), kInf);
    parent_.assign(graph.node_count(), kNoNode);
    settled_.assign(graph.node_count(), false);
}

double Router::edge_cost(const Edge& e, Metric metric) const noexcept {
    return metric == Metric::Distance ? e.length_m : e.travel_time_s();
}

double Router::heuristic(NodeId node, NodeId goal, Metric metric, Algorithm algorithm) const noexcept {
    if (algorithm == Algorithm::Dijkstra) {
        return 0.0;
    }
    const double straight = distance(graph_.position(node), graph_.position(goal));
    // Admissible: no road is shorter than the straight line, and no car is
    // faster than the fastest road in the network.
    return metric == Metric::Distance ? straight : straight / graph_.max_speed_mps();
}

// Resetting only the nodes the last query touched keeps a short query cheap
// even on a huge graph.
void Router::reset_touched() {
    for (NodeId n : touched_) {
        cost_[n] = kInf;
        parent_[n] = kNoNode;
        settled_[n] = false;
    }
    touched_.clear();
}

std::optional<Route> Router::shortest_path(NodeId from, NodeId to, Metric metric, Algorithm algorithm) {
    if (from >= graph_.node_count() || to >= graph_.node_count()) {
        throw std::out_of_range("Router: unknown node id");
    }
    reset_touched();
    stats_ = {};

    // (priority = cost so far + heuristic, node); min-heap.
    using QueueItem = std::pair<double, NodeId>;
    std::priority_queue<QueueItem, std::vector<QueueItem>, std::greater<>> open;

    cost_[from] = 0.0;
    touched_.push_back(from);
    open.emplace(heuristic(from, to, metric, algorithm), from);

    while (!open.empty()) {
        const auto [priority, node] = open.top();
        open.pop();
        // Lazy deletion: the queue may hold stale, worse entries for a node
        // whose cost was lowered after they were pushed.
        if (settled_[node]) {
            continue;
        }
        settled_[node] = true;
        ++stats_.nodes_settled;
        if (node == to) {
            return build_route(from, to, metric);
        }
        for (const Edge& e : graph_.edges_from(node)) {
            if (settled_[e.to]) {
                continue;
            }
            ++stats_.edges_relaxed;
            const double candidate = cost_[node] + edge_cost(e, metric);
            if (candidate < cost_[e.to]) {
                if (cost_[e.to] == kInf) {
                    touched_.push_back(e.to);
                }
                cost_[e.to] = candidate;
                parent_[e.to] = node;
                open.emplace(candidate + heuristic(e.to, to, metric, algorithm), e.to);
            }
        }
    }
    return std::nullopt;  // unreachable
}

Route Router::build_route(NodeId from, NodeId to, Metric metric) const {
    Route route;
    route.cost = cost_[to];
    for (NodeId n = to; n != kNoNode; n = parent_[n]) {
        route.nodes.push_back(n);
        if (n == from) {
            break;
        }
    }
    std::reverse(route.nodes.begin(), route.nodes.end());

    // Recompute both totals along the path, whichever metric was optimized.
    for (std::size_t i = 0; i + 1 < route.nodes.size(); ++i) {
        const NodeId a = route.nodes[i];
        const NodeId b = route.nodes[i + 1];
        const Edge* best = nullptr;
        for (const Edge& e : graph_.edges_from(a)) {
            if (e.to == b && (best == nullptr || edge_cost(e, metric) < edge_cost(*best, metric))) {
                best = &e;
            }
        }
        if (best == nullptr) {
            throw std::logic_error("Router: parent chain uses a missing edge");
        }
        route.length_m += best->length_m;
        route.travel_time_s += best->travel_time_s();
    }
    return route;
}

}  // namespace rp
