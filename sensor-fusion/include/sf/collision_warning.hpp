#pragma once

#include <cstdint>
#include <optional>
#include <string_view>
#include <vector>

#include "sf/tracker.hpp"

namespace sf {

enum class WarningLevel : std::uint8_t { None, Caution, Critical };

constexpr std::string_view to_string(WarningLevel level) noexcept {
    switch (level) {
        case WarningLevel::Caution:
            return "CAUTION";
        case WarningLevel::Critical:
            return "CRITICAL";
        default:
            return "none";
    }
}

struct WarningConfig {
    double lane_half_width = 1.8;   // m
    double caution_ttc = 2.7;       // s, typical forward-collision-warning threshold
    double critical_ttc = 1.6;      // s, typical automatic-emergency-braking threshold
    double min_closing_speed = 0.5; // m/s
    double max_lookahead = 2.0;     // s, how far ahead lateral motion is projected
};

struct Warning {
    WarningLevel level = WarningLevel::None;
    std::uint32_t track_id = 0;
    double ttc = 0.0;
};

// Forward collision warning from fused tracks.
//
// A confirmed track is "in path" if it is ahead of the ego vehicle and its
// lateral position, projected forward by its lateral speed (to catch cut-ins
// early), falls inside the ego lane. Time-to-collision is range divided by
// closing speed; the most urgent in-path track decides the warning level.
class CollisionWarning {
public:
    explicit CollisionWarning(WarningConfig config = {}) : config_(config) {}

    Warning evaluate(const std::vector<const Track*>& confirmed) const;
    std::optional<double> time_to_collision(const Track& track) const;

private:
    WarningConfig config_;
};

}  // namespace sf
