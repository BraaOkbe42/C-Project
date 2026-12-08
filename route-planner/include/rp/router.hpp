#pragma once

#include <cstddef>
#include <limits>
#include <optional>
#include <vector>

#include "rp/road_graph.hpp"

namespace rp {

enum class Metric { Distance, TravelTime };
enum class Algorithm { Dijkstra, AStar };

struct Route {
    std::vector<NodeId> nodes;  // from ... to
    double cost = 0.0;          // meters or seconds, depending on the metric
    double length_m = 0.0;
    double travel_time_s = 0.0;
};

struct SearchStats {
    std::size_t nodes_settled = 0;  // popped from the queue with a final cost
    std::size_t edges_relaxed = 0;
};

// Shortest-path search over a RoadGraph.
//
// Dijkstra settles nodes in order of distance from the start. A* adds a lower
// bound on the remaining cost (straight-line distance, or straight-line
// distance at the network's top speed for travel time), so it explores
// toward the goal and settles far fewer nodes, while still returning an
// optimal route because the bound never overestimates.
//
// The Router owns its working arrays and reuses them between queries, so
// repeated queries do not allocate. Not thread-safe: use one Router per
// thread (the graph itself can be shared).
class Router {
public:
    explicit Router(const RoadGraph& graph);

    std::optional<Route> shortest_path(NodeId from, NodeId to, Metric metric = Metric::TravelTime,
                                       Algorithm algorithm = Algorithm::AStar);

    const SearchStats& last_stats() const noexcept { return stats_; }

private:
    static constexpr double kInf = std::numeric_limits<double>::infinity();
    static constexpr NodeId kNoNode = std::numeric_limits<NodeId>::max();

    double edge_cost(const Edge& e, Metric metric) const noexcept;
    double heuristic(NodeId node, NodeId goal, Metric metric, Algorithm algorithm) const noexcept;
    void reset_touched();
    Route build_route(NodeId from, NodeId to, Metric metric) const;

    const RoadGraph& graph_;
    std::vector<double> cost_;
    std::vector<NodeId> parent_;
    std::vector<bool> settled_;
    std::vector<NodeId> touched_;  // nodes written in the last query, to reset cheaply
    SearchStats stats_;
};

}  // namespace rp
