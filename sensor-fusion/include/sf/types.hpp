#pragma once

#include <cstdint>
#include <string_view>

#include "sf/matrix.hpp"

namespace sf {

// Ego-vehicle frame: x points forward, y to the left, origin at the front
// bumper. All quantities are relative to the ego vehicle, in meters, m/s and
// seconds.
struct Vec2 {
    double x = 0.0;
    double y = 0.0;

    friend constexpr bool operator==(const Vec2&, const Vec2&) = default;
};

enum class SensorKind : std::uint8_t { Camera, Radar };

constexpr std::string_view to_string(SensorKind kind) noexcept {
    return kind == SensorKind::Camera ? "camera" : "radar";
}

// One measurement of one object, as reported by a sensor.
//
// The camera reports position only. The radar also measures the closing
// speed directly (Doppler), reported here as longitudinal velocity.
struct Detection {
    SensorKind sensor = SensorKind::Camera;
    double timestamp = 0.0;  // seconds since scenario start
    Vec2 position;
    double velocity_x = 0.0;  // radar only
    Vec2 position_sigma;      // 1-sigma measurement noise per axis
    double velocity_sigma = 0.0;
};

}  // namespace sf
