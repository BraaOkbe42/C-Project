#include "sf/scenario.hpp"

#include <algorithm>
#include <stdexcept>

namespace sf {

ObjectState ScenarioObject::state_at(double t) const {
    ObjectState s = initial;
    double time = 0.0;

    // Walks the timeline in pieces with constant acceleration and lateral
    // speed; within each piece the motion has a closed-form solution.
    auto advance = [&s, &time](double until, double ax, double vy) {
        const double dt = until - time;
        if (dt <= 0.0) {
            return;
        }
        s.position.x += s.velocity.x * dt + 0.5 * ax * dt * dt;
        s.velocity.x += ax * dt;
        s.position.y += vy * dt;
        s.velocity.y = vy;
        time = until;
    };

    std::vector<Maneuver> ordered = maneuvers;
    std::sort(ordered.begin(), ordered.end(),
              [](const Maneuver& a, const Maneuver& b) { return a.start < b.start; });
    for (const Maneuver& m : ordered) {
        if (t <= m.start) {
            break;
        }
        advance(m.start, 0.0, 0.0);  // coast until the maneuver starts
        advance(std::min(t, m.end), m.accel_x, m.lateral_speed);
        if (t < m.end) {
            return s;  // still in the middle of this maneuver
        }
        s.velocity.y = 0.0;  // lane change finished
    }
    advance(t, 0.0, 0.0);
    return s;
}

namespace {

constexpr double kLaneWidth = 3.5;

Scenario lead_braking() {
    return Scenario{
        "lead_braking",
        "Lead car 40 m ahead brakes hard at t=2 s; a car in the left lane is overtaking.",
        5.5,
        {
            {1, "lead car", {{40.0, 0.0}, {0.0, 0.0}}, {{2.0, 5.0, -6.0, 0.0}}},
            {2, "overtaking car", {{-5.0, kLaneWidth}, {3.0, 0.0}}, {}},
        },
    };
}

Scenario cut_in() {
    return Scenario{
        "cut_in",
        "A slower car in the left lane cuts in 18 m ahead of the ego vehicle.",
        6.0,
        {
            {1, "cutting-in car", {{22.0, kLaneWidth}, {-3.0, 0.0}}, {{1.5, 4.0, 0.0, -1.4}}},
            {2, "far lead car", {{70.0, 0.0}, {1.0, 0.0}}, {}},
        },
    };
}

Scenario clear_road() {
    return Scenario{
        "clear_road",
        "Traffic in neighbouring lanes and a lead car pulling away: no warning expected.",
        6.0,
        {
            {1, "lead car pulling away", {{30.0, 0.0}, {2.0, 0.0}}, {}},
            {2, "slow car, right lane", {{45.0, -kLaneWidth}, {-4.0, 0.0}}, {}},
            {3, "car, left lane", {{15.0, kLaneWidth}, {0.5, 0.0}}, {}},
        },
    };
}

}  // namespace

Scenario Scenario::by_name(const std::string& name) {
    if (name == "lead_braking") {
        return lead_braking();
    }
    if (name == "cut_in") {
        return cut_in();
    }
    if (name == "clear_road") {
        return clear_road();
    }
    throw std::invalid_argument("unknown scenario '" + name + "'");
}

std::vector<std::string> Scenario::names() { return {"lead_braking", "cut_in", "clear_road"}; }

}  // namespace sf
