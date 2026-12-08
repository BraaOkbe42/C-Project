// Dijkstra vs A* on a generated 400 x 400 grid city (160,000 intersections).

#include <chrono>
#include <cstdio>
#include <random>

#include "rp/road_graph.hpp"
#include "rp/router.hpp"

int main() {
    constexpr std::uint32_t kSide = 400;
    constexpr int kQueries = 200;
    const auto graph = rp::RoadGraph::make_grid(kSide, kSide, 100.0, 0.1, 1);
    std::printf("graph: %zu nodes, %zu edges\n", graph.node_count(), graph.edge_count());

    std::mt19937 rng(3);
    std::uniform_int_distribution<rp::NodeId> pick(0, static_cast<rp::NodeId>(graph.node_count() - 1));
    std::vector<std::pair<rp::NodeId, rp::NodeId>> queries;
    for (int i = 0; i < kQueries; ++i) {
        queries.emplace_back(pick(rng), pick(rng));
    }

    for (auto algorithm : {rp::Algorithm::Dijkstra, rp::Algorithm::AStar}) {
        rp::Router router(graph);
        std::size_t settled = 0;
        double total_cost = 0.0;
        const auto start = std::chrono::steady_clock::now();
        for (auto [from, to] : queries) {
            if (auto route = router.shortest_path(from, to, rp::Metric::TravelTime, algorithm)) {
                total_cost += route->cost;
            }
            settled += router.last_stats().nodes_settled;
        }
        const double ms =
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
        std::printf("%-8s  %7.2f ms/query  %8zu nodes settled/query  (sum of costs %.1f s)\n",
                    algorithm == rp::Algorithm::Dijkstra ? "Dijkstra" : "A*", ms / kQueries,
                    settled / kQueries, total_cost);
    }
    return 0;
}
