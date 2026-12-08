#include <gtest/gtest.h>

#include <random>
#include <sstream>

#include "rp/road_graph.hpp"
#include "rp/router.hpp"
#include "rp/spatial_index.hpp"

using namespace rp;

namespace {

// 0 --100m-- 1 --100m-- 2
//  \___________________/
//        250m, fast
RoadGraph triangle() {
    RoadGraph g;
    g.add_node({0, 0});
    g.add_node({100, 0});
    g.add_node({200, 0});
    g.add_edge(0, 1, 100.0, 10.0);  // 10 s
    g.add_edge(1, 2, 100.0, 10.0);  // 10 s
    g.add_edge(0, 2, 250.0, 50.0);  //  5 s
    g.finalize();
    return g;
}

}  // namespace

TEST(RoadGraph, CsrKeepsEachNodesEdges) {
    const auto g = triangle();
    EXPECT_EQ(g.node_count(), 3u);
    EXPECT_EQ(g.edge_count(), 3u);
    EXPECT_EQ(g.edges_from(0).size(), 2u);
    EXPECT_EQ(g.edges_from(1).size(), 1u);
    EXPECT_EQ(g.edges_from(2).size(), 0u);
}

TEST(RoadGraph, RejectsBadInput) {
    RoadGraph g;
    g.add_node({0, 0});
    EXPECT_THROW(g.add_edge(0, 5, 10.0), std::out_of_range);
    EXPECT_THROW(g.add_edge(0, 0, 1.0, 0.0), std::invalid_argument);
    g.finalize();
    EXPECT_THROW(g.add_node({1, 1}), std::logic_error);
}

TEST(Router, DistanceAndTimeChooseDifferentRoutes) {
    const auto g = triangle();
    Router router(g);
    const auto shortest = router.shortest_path(0, 2, Metric::Distance);
    ASSERT_TRUE(shortest);
    EXPECT_EQ(shortest->nodes, (std::vector<NodeId>{0, 1, 2}));
    EXPECT_DOUBLE_EQ(shortest->length_m, 200.0);

    const auto fastest = router.shortest_path(0, 2, Metric::TravelTime);
    ASSERT_TRUE(fastest);
    EXPECT_EQ(fastest->nodes, (std::vector<NodeId>{0, 2}));
    EXPECT_DOUBLE_EQ(fastest->travel_time_s, 5.0);
}

TEST(Router, SameStartAndGoal) {
    const auto g = triangle();
    Router router(g);
    const auto route = router.shortest_path(1, 1);
    ASSERT_TRUE(route);
    EXPECT_EQ(route->nodes, (std::vector<NodeId>{1}));
    EXPECT_EQ(route->cost, 0.0);
}

TEST(Router, UnreachableAndOneWay) {
    const auto g = triangle();
    Router router(g);
    EXPECT_FALSE(router.shortest_path(2, 0).has_value());  // all edges point away from 0
}

TEST(Router, ParsesMapAndUsesOneWayBypass) {
    std::istringstream map(R"(
        node 0 0 0
        node 1 1000 0
        node 2 2000 0
        road 0 1 50
        road 1 2 50
        oneway 0 2 120  # motorway, eastbound
    )");
    const auto g = RoadGraph::parse(map);
    Router router(g);
    EXPECT_EQ(router.shortest_path(0, 2)->nodes, (std::vector<NodeId>{0, 2}));
    EXPECT_EQ(router.shortest_path(2, 0)->nodes, (std::vector<NodeId>{2, 1, 0}));
}

TEST(RoadGraph, ParseErrorsReportTheLine) {
    std::istringstream map("node 0 0 0\nnode 1 10 0\nroad 0 7 50\n");
    try {
        (void)RoadGraph::parse(map);
        FAIL() << "expected ParseError";
    } catch (const ParseError& e) {
        EXPECT_EQ(e.line(), 3u);
    }
    std::istringstream bad_kind("node 0 0 0\nbridge 0 0\n");
    EXPECT_THROW((void)RoadGraph::parse(bad_kind), ParseError);
    std::istringstream gap("node 0 0 0\nnode 2 0 0\n");
    EXPECT_THROW((void)RoadGraph::parse(gap), ParseError);
}

// A* must return exactly Dijkstra's cost on every query (it is optimal with an
// admissible heuristic) while settling fewer nodes.
TEST(Router, AStarMatchesDijkstraOnRandomQueries) {
    const auto g = RoadGraph::make_grid(60, 60, 100.0, 0.2, 7);
    Router dijkstra(g);
    Router astar(g);
    std::mt19937 rng(11);
    std::uniform_int_distribution<NodeId> pick(0, static_cast<NodeId>(g.node_count() - 1));
    std::size_t dijkstra_settled = 0;
    std::size_t astar_settled = 0;

    for (int i = 0; i < 300; ++i) {
        const NodeId from = pick(rng);
        const NodeId to = pick(rng);
        for (auto metric : {Metric::Distance, Metric::TravelTime}) {
            const auto a = dijkstra.shortest_path(from, to, metric, Algorithm::Dijkstra);
            const auto b = astar.shortest_path(from, to, metric, Algorithm::AStar);
            ASSERT_EQ(a.has_value(), b.has_value());
            if (a) {
                ASSERT_NEAR(a->cost, b->cost, 1e-6) << from << " -> " << to;
                dijkstra_settled += dijkstra.last_stats().nodes_settled;
                astar_settled += astar.last_stats().nodes_settled;
            }
        }
    }
    EXPECT_LT(astar_settled, dijkstra_settled);
}

TEST(Router, RouteIsAValidPathWithConsistentTotals) {
    const auto g = RoadGraph::make_grid(30, 30, 50.0, 0.1, 5);
    Router router(g);
    const auto route = router.shortest_path(0, static_cast<NodeId>(g.node_count() - 1), Metric::Distance);
    ASSERT_TRUE(route);
    double length = 0.0;
    for (std::size_t i = 0; i + 1 < route->nodes.size(); ++i) {
        bool found = false;
        for (const auto& e : g.edges_from(route->nodes[i])) {
            if (e.to == route->nodes[i + 1]) {
                found = true;
                length += e.length_m;
                break;
            }
        }
        ASSERT_TRUE(found) << "no edge " << route->nodes[i] << " -> " << route->nodes[i + 1];
    }
    EXPECT_NEAR(length, route->length_m, 1e-6);
    EXPECT_NEAR(route->cost, route->length_m, 1e-6);
}

TEST(SpatialIndex, NearestMatchesBruteForce) {
    const auto g = RoadGraph::make_grid(25, 25, 80.0, 0.0, 1);
    const SpatialIndex index(g, 150.0);
    std::mt19937 rng(2);
    std::uniform_real_distribution<double> coord(-500.0, 2500.0);  // includes points outside the map
    for (int i = 0; i < 500; ++i) {
        const Point p{coord(rng), coord(rng)};
        double best = std::numeric_limits<double>::infinity();
        for (NodeId n = 0; n < g.node_count(); ++n) {
            best = std::min(best, distance(p, g.position(n)));
        }
        const auto found = index.nearest(p);
        ASSERT_TRUE(found);
        ASSERT_NEAR(distance(p, g.position(*found)), best, 1e-9);
    }
}
