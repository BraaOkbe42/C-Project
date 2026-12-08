#include "sf/collision_warning.hpp"

#include <algorithm>
#include <cmath>

namespace sf {

std::optional<double> CollisionWarning::time_to_collision(const Track& track) const {
    const Vec2 p = track.position();
    const Vec2 v = track.velocity();
    const double closing_speed = -v.x;
    if (p.x <= 0.0 || closing_speed < config_.min_closing_speed) {
        return std::nullopt;
    }
    const double ttc = p.x / closing_speed;
    const double lookahead = std::min(ttc, config_.max_lookahead);
    const double projected_y = p.y + v.y * lookahead;
    const bool in_lane_now = std::abs(p.y) < config_.lane_half_width;
    const bool in_lane_soon = std::abs(projected_y) < config_.lane_half_width;
    if (!in_lane_now && !in_lane_soon) {
        return std::nullopt;
    }
    return ttc;
}

Warning CollisionWarning::evaluate(const std::vector<const Track*>& confirmed) const {
    Warning worst;
    double worst_ttc = config_.caution_ttc;
    for (const Track* track : confirmed) {
        const auto ttc = time_to_collision(*track);
        if (!ttc || *ttc >= worst_ttc) {
            continue;
        }
        worst_ttc = *ttc;
        worst.track_id = track->id;
        worst.ttc = *ttc;
        worst.level = *ttc < config_.critical_ttc ? WarningLevel::Critical : WarningLevel::Caution;
    }
    return worst;
}

}  // namespace sf
