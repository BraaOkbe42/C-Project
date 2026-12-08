#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include "sf/collision_warning.hpp"
#include "sf/scenario.hpp"
#include "sf/sensor.hpp"
#include "sf/tracker.hpp"

namespace sf {

struct TrackSnapshot {
    std::uint32_t id = 0;
    Vec2 position;
    Vec2 velocity;
    bool fused = false;  // has been updated by both camera and radar

    friend bool operator==(const TrackSnapshot&, const TrackSnapshot&) = default;
};

// Fusion output after one sensor scan was processed.
struct Frame {
    double time = 0.0;
    SensorKind sensor = SensorKind::Camera;
    std::vector<TrackSnapshot> tracks;  // confirmed tracks
    Warning warning;
};

struct PipelineStats {
    std::size_t camera_detections = 0;
    std::size_t radar_detections = 0;
    std::size_t max_reorder_buffer = 0;  // batches held back waiting for a slower sensor
};

struct PipelineResult {
    std::vector<Frame> frames;
    PipelineStats stats;
};

struct PipelineOptions {
    std::uint32_t seed = 1;
    bool realtime = false;  // sensors sleep between scans, like real hardware
    TrackerConfig tracker;
    WarningConfig warning;
};

// Runs the simulation end to end:
//
//   sensor threads (one per sensor)  --batches-->  ConcurrentQueue  -->  fusion thread
//
// Each sensor thread scans the scenario at its own rate and pushes one batch
// per scan (empty batches too, as heartbeats). Batches from different sensors
// arrive in whatever order the threads happen to run, but the tracker needs
// time order, so the fusion thread holds batches in a reorder buffer (min-heap
// by timestamp) and releases a batch only when every still-running sensor has
// reported a timestamp at least as late (the "watermark"). The output is
// therefore deterministic for a given seed, however the threads interleave.
class FusionPipeline {
public:
    explicit FusionPipeline(std::vector<std::unique_ptr<Sensor>> sensors);

    PipelineResult run(const Scenario& scenario, const PipelineOptions& options) const;

private:
    std::vector<std::unique_ptr<Sensor>> sensors_;
};

}  // namespace sf
