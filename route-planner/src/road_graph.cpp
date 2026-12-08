#include "rp/road_graph.hpp"

#include <algorithm>
#include <cmath>
#include <random>
#include <sstream>

namespace rp {

double distance(Point a, Point b) noexcept { return std::hypot(a.x - b.x, a.y - b.y); }

void RoadGraph::check_node(NodeId id, const char* what) const {
    if (id >= positions_.size()) {
        throw std::out_of_range(std::string("RoadGraph: unknown ") + what + " node " +
                                std::to_string(id));
    }
}

void RoadGraph::check_mutable() const {
    if (finalized_) {
        throw std::logic_error("RoadGraph: cannot modify after finalize()");
    }
}

NodeId RoadGraph::add_node(Point position) {
    check_mutable();
    positions_.push_back(position);
    return static_cast<NodeId>(positions_.size() - 1);
}

void RoadGraph::add_edge(NodeId from, NodeId to, double speed_mps) {
    check_node(from, "source");
    check_node(to, "target");
    add_edge(from, to, distance(positions_[from], positions_[to]), speed_mps);
}

void RoadGraph::add_edge(NodeId from, NodeId to, double length_m, double speed_mps) {
    check_mutable();
    check_node(from, "source");
    check_node(to, "target");
    if (!(length_m >= 0.0) || !(speed_mps > 0.0)) {
        throw std::invalid_argument("RoadGraph: length must be >= 0 and speed > 0");
    }
    pending_.push_back(PendingEdge{from, Edge{to, length_m, speed_mps}});
    max_speed_mps_ = std::max(max_speed_mps_, speed_mps);
}

void RoadGraph::add_road(NodeId a, NodeId b, double speed_mps) {
    add_edge(a, b, speed_mps);
    add_edge(b, a, speed_mps);
}

// Counting sort of the edges by source node: O(V + E).
void RoadGraph::finalize() {
    check_mutable();
    offsets_.assign(positions_.size() + 1, 0);
    for (const auto& p : pending_) {
        ++offsets_[p.from + 1];
    }
    for (std::size_t i = 1; i < offsets_.size(); ++i) {
        offsets_[i] += offsets_[i - 1];
    }
    edges_.resize(pending_.size());
    std::vector<std::uint32_t> cursor(offsets_.begin(), offsets_.end() - 1);
    for (const auto& p : pending_) {
        edges_[cursor[p.from]++] = p.edge;
    }
    pending_.clear();
    pending_.shrink_to_fit();
    finalized_ = true;
}

std::span<const Edge> RoadGraph::edges_from(NodeId id) const {
    if (!finalized_) {
        throw std::logic_error("RoadGraph: call finalize() before searching");
    }
    check_node(id, "source");
    return {edges_.data() + offsets_[id], offsets_[id + 1] - offsets_[id]};
}

RoadGraph RoadGraph::parse(std::istream& in) {
    RoadGraph graph;
    std::string line;
    std::size_t line_no = 0;
    while (std::getline(in, line)) {
        ++line_no;
        if (const auto hash = line.find('#'); hash != std::string::npos) {
            line.erase(hash);
        }
        std::istringstream fields(line);
        std::string kind;
        if (!(fields >> kind)) {
            continue;  // blank or comment-only line
        }
        try {
            if (kind == "node") {
                long long id = 0;
                Point p;
                if (!(fields >> id >> p.x >> p.y)) {
                    throw ParseError(line_no, "expected: node <id> <x> <y>");
                }
                if (id != static_cast<long long>(graph.node_count())) {
                    throw ParseError(line_no, "node ids must be sequential, expected " +
                                                  std::to_string(graph.node_count()));
                }
                graph.add_node(p);
            } else if (kind == "road" || kind == "oneway") {
                long long from = 0;
                long long to = 0;
                double speed_kmh = 0.0;
                if (!(fields >> from >> to >> speed_kmh)) {
                    throw ParseError(line_no, "expected: " + kind + " <from> <to> <speed_kmh>");
                }
                if (from < 0 || to < 0) {
                    throw ParseError(line_no, "negative node id");
                }
                const double speed_mps = speed_kmh / 3.6;
                const auto a = static_cast<NodeId>(from);
                const auto b = static_cast<NodeId>(to);
                if (kind == "road") {
                    graph.add_road(a, b, speed_mps);
                } else {
                    graph.add_edge(a, b, speed_mps);
                }
            } else {
                throw ParseError(line_no, "unknown record '" + kind + "'");
            }
            std::string extra;
            if (fields >> extra) {
                throw ParseError(line_no, "unexpected '" + extra + "'");
            }
        } catch (const ParseError&) {
            throw;
        } catch (const std::exception& e) {
            // Wrap graph errors (unknown node, bad speed) with the line number.
            throw ParseError(line_no, e.what());
        }
    }
    graph.finalize();
    return graph;
}

RoadGraph RoadGraph::make_grid(std::uint32_t rows, std::uint32_t cols, double spacing_m,
                               double blocked_fraction, std::uint32_t seed) {
    RoadGraph graph;
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    const double speeds_kmh[] = {30.0, 50.0, 50.0, 70.0, 90.0};
    std::uniform_int_distribution<std::size_t> pick_speed(0, std::size(speeds_kmh) - 1);

    for (std::uint32_t r = 0; r < rows; ++r) {
        for (std::uint32_t c = 0; c < cols; ++c) {
            graph.add_node({c * spacing_m, r * spacing_m});
        }
    }
    auto id = [cols](std::uint32_t r, std::uint32_t c) { return r * cols + c; };
    auto maybe_road = [&](NodeId a, NodeId b) {
        if (unit(rng) >= blocked_fraction) {
            graph.add_road(a, b, speeds_kmh[pick_speed(rng)] / 3.6);
        }
    };
    for (std::uint32_t r = 0; r < rows; ++r) {
        for (std::uint32_t c = 0; c < cols; ++c) {
            if (c + 1 < cols) {
                maybe_road(id(r, c), id(r, c + 1));
            }
            if (r + 1 < rows) {
                maybe_road(id(r, c), id(r + 1, c));
            }
        }
    }
    graph.finalize();
    return graph;
}

}  // namespace rp
