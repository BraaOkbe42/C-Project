#pragma once

#include <cstdint>
#include <span>
#include <vector>

#include "sf/kalman_filter.hpp"
#include "sf/types.hpp"

namespace sf {

struct TrackerConfig {
    double acceleration_sigma = 5.0;   // m/s^2, how hard objects may maneuver (hard braking)
    double gate_chi2 = 9.21;           // 99% gate for 2 degrees of freedom
    double spawn_exclusion_chi2 = 30.0; // no new track this close to an existing one
    double merge_chi2 = 4.0;           // two tracks this close are the same object
    double velocity_gate_chi2 = 10.83; // 99.9% gate for radar Doppler, 1 degree of freedom
    double confirm_velocity_sigma = 2.0; // m/s, velocity must have converged to confirm
    int hits_to_confirm = 3;           // tentative -> confirmed
    double max_coast_s = 0.6;          // delete after this long without updates
    double initial_velocity_sigma = 15.0;
};

enum class TrackStatus : std::uint8_t { Tentative, Confirmed };

struct Track {
    std::uint32_t id = 0;
    TrackStatus status = TrackStatus::Tentative;
    KalmanFilter filter;
    double last_update = 0.0;  // timestamp of the last associated detection
    double time = 0.0;         // timestamp the filter state refers to
    int hits = 0;
    bool seen_by_camera = false;
    bool seen_by_radar = false;

    Vec2 position() const { return {filter.state()[0], filter.state()[1]}; }
    Vec2 velocity() const { return {filter.state()[2], filter.state()[3]}; }
};

// Multi-object tracker that fuses camera and radar detections.
//
// For each batch of detections that share a timestamp, process():
//   1. deletes tracks that have coasted too long without an update,
//   2. predicts every track to that time,
//   3. associates detections to tracks and updates them: all (track,
//      detection) pairs inside the Mahalanobis gate (and, for radar, the
//      Doppler velocity gate) are sorted by distance and assigned greedily,
//      closest first, confirmed tracks before tentative ones; each matched
//      track is updated with the sensor's own measurement model (camera:
//      position; radar: position and velocity),
//   4. starts a tentative track for every unmatched detection that is not
//      just an outlier measurement of an existing track, and
//   5. merges duplicate tracks that converged onto the same object.
//
// Detections must arrive in non-decreasing time order.
class Tracker {
public:
    explicit Tracker(TrackerConfig config = {});

    void process(std::span<const Detection> batch);

    const std::vector<Track>& tracks() const noexcept { return tracks_; }
    std::vector<const Track*> confirmed_tracks() const;
    double time() const noexcept { return time_; }

private:
    double gate_distance(const Track& track, const Detection& d) const;
    bool velocity_consistent(const Track& track, const Detection& d) const;
    void associate(std::span<const Detection> batch, TrackStatus status, std::vector<bool>& detection_used);
    void update_track(Track& track, const Detection& d) const;
    void start_track(const Detection& d);
    void merge_duplicates();

    TrackerConfig config_;
    std::vector<Track> tracks_;
    std::uint32_t next_id_ = 1;
    double time_ = 0.0;
};

}  // namespace sf
