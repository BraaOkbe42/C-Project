#pragma once

#include <cstdint>
#include <memory>
#include <random>
#include <vector>

#include "sf/scenario.hpp"
#include "sf/types.hpp"

namespace sf {

// A simulated sensor. Each concrete sensor has its own field of view, noise
// model, detection probability and false-alarm behavior; measure() draws one
// scan of noisy detections from the ground truth at time t.
class Sensor {
public:
    virtual ~Sensor() = default;
    Sensor() = default;
    Sensor(const Sensor&) = delete;
    Sensor& operator=(const Sensor&) = delete;

    virtual SensorKind kind() const noexcept = 0;
    virtual double rate_hz() const noexcept = 0;
    virtual std::vector<Detection> measure(const Scenario& scenario, double t, std::mt19937& rng) const = 0;
};

// Good lateral accuracy, range error that grows with distance, no velocity.
class CameraSensor final : public Sensor {
public:
    SensorKind kind() const noexcept override { return SensorKind::Camera; }
    double rate_hz() const noexcept override { return 30.0; }
    std::vector<Detection> measure(const Scenario& scenario, double t, std::mt19937& rng) const override;

    static constexpr double kMaxRange = 80.0;
    static constexpr double kHalfFov = 0.45;  // rad, about +/- 26 degrees
    static constexpr double kDetectionProbability = 0.95;
};

// Accurate range and Doppler velocity, poor lateral accuracy, longer range,
// and occasional clutter (false detections from guardrails, signs, ...).
class RadarSensor final : public Sensor {
public:
    SensorKind kind() const noexcept override { return SensorKind::Radar; }
    double rate_hz() const noexcept override { return 20.0; }
    std::vector<Detection> measure(const Scenario& scenario, double t, std::mt19937& rng) const override;

    static constexpr double kMaxRange = 150.0;
    static constexpr double kHalfFov = 0.3;
    static constexpr double kDetectionProbability = 0.9;
    static constexpr double kClutterProbability = 0.15;  // per scan
};

std::vector<std::unique_ptr<Sensor>> make_default_sensors();

}  // namespace sf
