#include "sf/sensor.hpp"

#include <cmath>

namespace sf {

namespace {

bool in_field_of_view(Vec2 p, double max_range, double half_fov) {
    if (p.x <= 0.5) {
        return false;
    }
    const double range = std::hypot(p.x, p.y);
    return range <= max_range && std::abs(std::atan2(p.y, p.x)) <= half_fov;
}

}  // namespace

std::vector<Detection> CameraSensor::measure(const Scenario& scenario, double t, std::mt19937& rng) const {
    std::bernoulli_distribution detected(kDetectionProbability);
    std::normal_distribution<double> noise(0.0, 1.0);
    std::vector<Detection> out;
    for (const auto& object : scenario.objects) {
        const ObjectState truth = object.state_at(t);
        if (!in_field_of_view(truth.position, kMaxRange, kHalfFov) || !detected(rng)) {
            continue;
        }
        // Monocular range comes from the object's size in the image, so its
        // error grows with distance.
        const Vec2 sigma{0.3 + 0.02 * truth.position.x, 0.15};
        Detection d;
        d.sensor = SensorKind::Camera;
        d.timestamp = t;
        d.position = {truth.position.x + sigma.x * noise(rng), truth.position.y + sigma.y * noise(rng)};
        d.position_sigma = sigma;
        out.push_back(d);
    }
    return out;
}

std::vector<Detection> RadarSensor::measure(const Scenario& scenario, double t, std::mt19937& rng) const {
    std::bernoulli_distribution detected(kDetectionProbability);
    std::bernoulli_distribution clutter(kClutterProbability);
    std::normal_distribution<double> noise(0.0, 1.0);
    std::vector<Detection> out;
    for (const auto& object : scenario.objects) {
        const ObjectState truth = object.state_at(t);
        if (!in_field_of_view(truth.position, kMaxRange, kHalfFov) || !detected(rng)) {
            continue;
        }
        // Angular resolution is poor, so lateral error grows with distance.
        const Vec2 sigma{0.25, 0.3 + 0.015 * truth.position.x};
        constexpr double velocity_sigma = 0.2;
        Detection d;
        d.sensor = SensorKind::Radar;
        d.timestamp = t;
        d.position = {truth.position.x + sigma.x * noise(rng), truth.position.y + sigma.y * noise(rng)};
        d.velocity_x = truth.velocity.x + velocity_sigma * noise(rng);
        d.position_sigma = sigma;
        d.velocity_sigma = velocity_sigma;
        out.push_back(d);
    }
    if (clutter(rng)) {
        std::uniform_real_distribution<double> x(5.0, 100.0);
        std::uniform_real_distribution<double> y(-6.0, 6.0);
        std::uniform_real_distribution<double> vx(-30.0, 5.0);
        Detection d;
        d.sensor = SensorKind::Radar;
        d.timestamp = t;
        d.position = {x(rng), y(rng)};
        d.velocity_x = vx(rng);
        d.position_sigma = {0.25, 0.3 + 0.015 * d.position.x};
        d.velocity_sigma = 0.2;
        out.push_back(d);
    }
    return out;
}

std::vector<std::unique_ptr<Sensor>> make_default_sensors() {
    std::vector<std::unique_ptr<Sensor>> sensors;
    sensors.push_back(std::make_unique<CameraSensor>());
    sensors.push_back(std::make_unique<RadarSensor>());
    return sensors;
}

}  // namespace sf
