#pragma once

#include <cstddef>
#include <optional>
#include <vector>

#include "rp/road_graph.hpp"

namespace rp {

// Uniform-grid index for "which intersection is closest to this point?",
// used to snap a GPS-like position onto the road network.
//
// Nodes are bucketed into square cells. A query scans rings of cells around
// the query point, growing outward, and stops once the next ring is farther
// away than the best match found so far.
class SpatialIndex {
public:
    SpatialIndex(const RoadGraph& graph, double cell_size_m);

    std::optional<NodeId> nearest(Point p) const;

private:
    struct Cell {
        long long cx;
        long long cy;
    };
    Cell cell_of(Point p) const noexcept;
    const std::vector<NodeId>* bucket(long long cx, long long cy) const noexcept;

    const RoadGraph& graph_;
    double cell_size_;
    Point origin_;
    long long cols_ = 0;
    long long rows_ = 0;
    std::vector<std::vector<NodeId>> buckets_;
};

}  // namespace rp
