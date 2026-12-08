#include "rp/spatial_index.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace rp {

SpatialIndex::SpatialIndex(const RoadGraph& graph, double cell_size_m)
    : graph_(graph), cell_size_(cell_size_m) {
    if (!(cell_size_m > 0.0)) {
        throw std::invalid_argument("SpatialIndex: cell size must be positive");
    }
    if (graph.node_count() == 0) {
        return;
    }
    Point min_p = graph.position(0);
    Point max_p = min_p;
    for (NodeId n = 0; n < graph.node_count(); ++n) {
        const Point p = graph.position(n);
        min_p = {std::min(min_p.x, p.x), std::min(min_p.y, p.y)};
        max_p = {std::max(max_p.x, p.x), std::max(max_p.y, p.y)};
    }
    origin_ = min_p;
    cols_ = static_cast<long long>((max_p.x - min_p.x) / cell_size_) + 1;
    rows_ = static_cast<long long>((max_p.y - min_p.y) / cell_size_) + 1;
    buckets_.resize(static_cast<std::size_t>(cols_ * rows_));
    for (NodeId n = 0; n < graph.node_count(); ++n) {
        const Cell c = cell_of(graph.position(n));
        buckets_[static_cast<std::size_t>(c.cy * cols_ + c.cx)].push_back(n);
    }
}

SpatialIndex::Cell SpatialIndex::cell_of(Point p) const noexcept {
    auto clamp_cell = [](double v, long long count) {
        const auto c = static_cast<long long>(std::floor(v));
        return std::clamp<long long>(c, 0, count - 1);
    };
    return {clamp_cell((p.x - origin_.x) / cell_size_, cols_),
            clamp_cell((p.y - origin_.y) / cell_size_, rows_)};
}

const std::vector<NodeId>* SpatialIndex::bucket(long long cx, long long cy) const noexcept {
    if (cx < 0 || cy < 0 || cx >= cols_ || cy >= rows_) {
        return nullptr;
    }
    return &buckets_[static_cast<std::size_t>(cy * cols_ + cx)];
}

std::optional<NodeId> SpatialIndex::nearest(Point p) const {
    if (buckets_.empty()) {
        return std::nullopt;
    }
    const Cell center = cell_of(p);
    // Distance from p to the indexed bounding box (zero inside it), so that
    // points outside the map are handled too.
    const double outside_x = std::max({origin_.x - p.x, p.x - (origin_.x + static_cast<double>(cols_) * cell_size_), 0.0});
    const double outside_y = std::max({origin_.y - p.y, p.y - (origin_.y + static_cast<double>(rows_) * cell_size_), 0.0});
    const double offset = std::hypot(outside_x, outside_y);

    std::optional<NodeId> best;
    double best_dist = std::numeric_limits<double>::infinity();
    const long long max_ring = std::max(cols_, rows_);
    for (long long ring = 0; ring <= max_ring; ++ring) {
        // Let q be p projected onto the indexed box (q lies in the center
        // cell). Every point x in ring r is at least (r - 1) cells from q, and
        // for a convex box |p - x|^2 >= |p - q|^2 + |q - x|^2.
        const double ring_min_dist =
            std::hypot(offset, static_cast<double>(std::max(0LL, ring - 1)) * cell_size_);
        if (best && ring_min_dist > best_dist) {
            break;
        }
        for (long long dy = -ring; dy <= ring; ++dy) {
            for (long long dx = -ring; dx <= ring; ++dx) {
                if (std::max(std::llabs(dx), std::llabs(dy)) != ring) {
                    continue;  // interior cells were scanned by earlier rings
                }
                const auto* nodes = bucket(center.cx + dx, center.cy + dy);
                if (nodes == nullptr) {
                    continue;
                }
                for (NodeId n : *nodes) {
                    const double d = distance(p, graph_.position(n));
                    if (d < best_dist) {
                        best_dist = d;
                        best = n;
                    }
                }
            }
        }
    }
    return best;
}

}  // namespace rp
