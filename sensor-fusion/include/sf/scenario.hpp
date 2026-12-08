#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "sf/types.hpp"

namespace sf {

// Ground truth for the simulation: objects whose motion relative to the ego
// vehicle is given by an initial state plus timed maneuvers.
struct Maneuver {
    double start = 0.0;          // s
    double end = 0.0;            // s
    double accel_x = 0.0;        // relative longitudinal acceleration, m/s^2
    double lateral_speed = 0.0;  // m/s while the maneuver lasts (lane change)
};

struct ObjectState {
    Vec2 position;
    Vec2 velocity;
};

struct ScenarioObject {
    std::uint32_t id = 0;
    std::string label;
    ObjectState initial;
    std::vector<Maneuver> maneuvers;

    // Integrates the maneuvers in closed form; safe to call concurrently.
    ObjectState state_at(double t) const;
};

struct Scenario {
    std::string name;
    std::string description;
    double duration = 0.0;
    std::vector<ScenarioObject> objects;

    // Built-in scenarios: "lead_braking", "cut_in", "clear_road".
    static Scenario by_name(const std::string& name);
    static std::vector<std::string> names();
};

}  // namespace sf
