// Command-line route planner.
//
//   route_cli <map.txt> <from_x> <from_y> <to_x> <to_y> [--distance] [--dijkstra]
//
// Snaps both points to the nearest intersection, finds the fastest (or with
// --distance, the shortest) route, and prints it with search statistics.

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <fstream>
#include <string>
#include <string_view>

#include "rp/road_graph.hpp"
#include "rp/router.hpp"
#include "rp/spatial_index.hpp"

int main(int argc, char** argv) {
    if (argc < 6) {
        std::fprintf(stderr,
                     "usage: %s <map.txt> <from_x> <from_y> <to_x> <to_y> [--distance] [--dijkstra]\n",
                     argv[0]);
        return 2;
    }
    try {
        std::ifstream file(argv[1]);
        if (!file) {
            std::fprintf(stderr, "cannot open %s\n", argv[1]);
            return 1;
        }
        const rp::RoadGraph graph = rp::RoadGraph::parse(file);

        rp::Metric metric = rp::Metric::TravelTime;
        rp::Algorithm algorithm = rp::Algorithm::AStar;
        for (int i = 6; i < argc; ++i) {
            const std::string_view flag = argv[i];
            if (flag == "--distance") {
                metric = rp::Metric::Distance;
            } else if (flag == "--dijkstra") {
                algorithm = rp::Algorithm::Dijkstra;
            } else {
                std::fprintf(stderr, "unknown option %s\n", argv[i]);
                return 2;
            }
        }

        const rp::SpatialIndex index(graph, 100.0);
        const auto from = index.nearest({std::stod(argv[2]), std::stod(argv[3])});
        const auto to = index.nearest({std::stod(argv[4]), std::stod(argv[5])});
        if (!from || !to) {
            std::fprintf(stderr, "map has no intersections\n");
            return 1;
        }

        rp::Router router(graph);
        const auto start = std::chrono::steady_clock::now();
        const auto route = router.shortest_path(*from, *to, metric, algorithm);
        const auto micros = std::chrono::duration_cast<std::chrono::microseconds>(
                                std::chrono::steady_clock::now() - start)
                                .count();

        if (!route) {
            std::printf("no route from node %u to node %u\n", *from, *to);
            return 1;
        }
        std::printf("route:");
        for (rp::NodeId n : route->nodes) {
            std::printf(" %u", n);
        }
        std::printf("\nlength: %.0f m, time: %.0f s\n", route->length_m, route->travel_time_s);
        std::printf("settled %zu nodes in %lld us\n", router.last_stats().nodes_settled,
                    static_cast<long long>(micros));
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "error: %s\n", e.what());
        return 1;
    }
}
