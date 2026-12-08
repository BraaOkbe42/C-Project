#pragma once

#include <cstdint>
#include <istream>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

namespace rp {

using NodeId = std::uint32_t;

struct Point {
    double x = 0.0;  // meters
    double y = 0.0;  // meters
};

double distance(Point a, Point b) noexcept;

struct Edge {
    NodeId to;
    double length_m;
    double speed_mps;  // speed limit

    double travel_time_s() const noexcept { return length_m / speed_mps; }
};

class ParseError : public std::runtime_error {
public:
    ParseError(std::size_t line, const std::string& message)
        : std::runtime_error("line " + std::to_string(line) + ": " + message), line_(line) {}
    std::size_t line() const noexcept { return line_; }

private:
    std::size_t line_;
};

// A directed road network stored as an adjacency list in compressed sparse
// row (CSR) form after finalize(): all edges in one contiguous array, with
// each node's edges in a slice. This keeps the hot loop of the search
// cache-friendly compared with a vector of vectors.
class RoadGraph {
public:
    NodeId add_node(Point position);
    void add_edge(NodeId from, NodeId to, double speed_mps);           // length from geometry
    void add_edge(NodeId from, NodeId to, double length_m, double speed_mps);
    void add_road(NodeId a, NodeId b, double speed_mps);               // both directions

    // Builds the CSR arrays. Must be called after the last add_* and before
    // searching; adding again after finalize() throws.
    void finalize();
    bool finalized() const noexcept { return finalized_; }

    std::size_t node_count() const noexcept { return positions_.size(); }
    std::size_t edge_count() const noexcept { return finalized_ ? edges_.size() : pending_.size(); }
    Point position(NodeId id) const { return positions_.at(id); }
    std::span<const Edge> edges_from(NodeId id) const;
    double max_speed_mps() const noexcept { return max_speed_mps_; }

    // Text format, one record per line ('#' starts a comment):
    //   node <id> <x_m> <y_m>
    //   road <from> <to> <speed_kmh>      two-way, length from coordinates
    //   oneway <from> <to> <speed_kmh>    one-way
    // Node ids must be 0, 1, 2, ... in order. Throws ParseError with the line.
    static RoadGraph parse(std::istream& in);

    // A rows x cols grid city with `spacing_m` between intersections, random
    // speed limits and a fraction of blocked streets; deterministic per seed.
    static RoadGraph make_grid(std::uint32_t rows, std::uint32_t cols, double spacing_m,
                               double blocked_fraction, std::uint32_t seed);

private:
    struct PendingEdge {
        NodeId from;
        Edge edge;
    };

    void check_node(NodeId id, const char* what) const;
    void check_mutable() const;

    std::vector<Point> positions_;
    std::vector<PendingEdge> pending_;
    std::vector<std::uint32_t> offsets_;  // node i's edges: [offsets_[i], offsets_[i+1])
    std::vector<Edge> edges_;
    double max_speed_mps_ = 0.0;
    bool finalized_ = false;
};

}  // namespace rp
