#include "sf/fusion_pipeline.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <queue>
#include <stdexcept>
#include <thread>

#include "sf/concurrent_queue.hpp"

namespace sf {

namespace {

struct Batch {
    std::size_t sensor_index = 0;
    SensorKind kind = SensorKind::Camera;
    double timestamp = 0.0;
    std::vector<Detection> detections;
    bool end_of_stream = false;
};

// Min-heap order: earliest first; at equal times, a fixed sensor order keeps
// the result deterministic.
struct LaterBatch {
    bool operator()(const Batch& a, const Batch& b) const noexcept {
        if (a.timestamp != b.timestamp) {
            return a.timestamp > b.timestamp;
        }
        return a.sensor_index > b.sensor_index;
    }
};

}  // namespace

FusionPipeline::FusionPipeline(std::vector<std::unique_ptr<Sensor>> sensors) : sensors_(std::move(sensors)) {
    if (sensors_.empty()) {
        throw std::invalid_argument("FusionPipeline: at least one sensor is required");
    }
}

PipelineResult FusionPipeline::run(const Scenario& scenario, const PipelineOptions& options) const {
    ConcurrentQueue<Batch> queue;

    // ---- Producers: one thread per sensor --------------------------------
    std::vector<std::jthread> producers;
    producers.reserve(sensors_.size());
    for (std::size_t i = 0; i < sensors_.size(); ++i) {
        producers.emplace_back([&, i] {
            const Sensor& sensor = *sensors_[i];
            std::mt19937 rng(options.seed * 7919U + static_cast<std::uint32_t>(i));
            const auto start = std::chrono::steady_clock::now();
            const auto scans = static_cast<long>(std::floor(scenario.duration * sensor.rate_hz()));
            for (long k = 0; k <= scans; ++k) {
                // Integer tick count avoids accumulating floating-point drift.
                const double t = static_cast<double>(k) / sensor.rate_hz();
                if (options.realtime) {
                    std::this_thread::sleep_until(start + std::chrono::duration<double>(t));
                }
                queue.push(Batch{i, sensor.kind(), t, sensor.measure(scenario, t, rng), false});
            }
            queue.push(Batch{i, sensor.kind(), std::numeric_limits<double>::infinity(), {}, true});
        });
    }

    // ---- Consumer: reorder, track, warn -----------------------------------
    PipelineResult result;
    Tracker tracker(options.tracker);
    const CollisionWarning warner(options.warning);
    std::priority_queue<Batch, std::vector<Batch>, LaterBatch> reorder;
    std::vector<double> latest(sensors_.size(), -std::numeric_limits<double>::infinity());
    std::size_t finished = 0;

    auto watermark = [&latest] { return *std::min_element(latest.begin(), latest.end()); };

    auto process = [&](const Batch& batch) {
        tracker.process(batch.detections);
        Frame frame;
        frame.time = batch.timestamp;
        frame.sensor = batch.kind;
        const auto confirmed = tracker.confirmed_tracks();
        for (const Track* t : confirmed) {
            frame.tracks.push_back(
                TrackSnapshot{t->id, t->position(), t->velocity(), t->seen_by_camera && t->seen_by_radar});
        }
        frame.warning = warner.evaluate(confirmed);
        result.frames.push_back(std::move(frame));
    };

    while (finished < sensors_.size()) {
        auto batch = queue.pop();
        if (!batch) {
            break;
        }
        latest[batch->sensor_index] = batch->timestamp;  // infinity once a sensor is done
        if (batch->end_of_stream) {
            ++finished;
        } else {
            if (batch->kind == SensorKind::Camera) {
                result.stats.camera_detections += batch->detections.size();
            } else {
                result.stats.radar_detections += batch->detections.size();
            }
            reorder.push(std::move(*batch));
            result.stats.max_reorder_buffer = std::max(result.stats.max_reorder_buffer, reorder.size());
        }
        // Release everything no sensor can still undercut.
        const double safe_until = watermark();
        while (!reorder.empty() && reorder.top().timestamp <= safe_until) {
            process(reorder.top());
            reorder.pop();
        }
    }
    queue.close();
    return result;  // jthreads join on destruction
}

}  // namespace sf
