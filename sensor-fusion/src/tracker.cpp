#include "sf/tracker.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <tuple>

namespace sf {

namespace {

constexpr Matrix<2, 4> kPositionH{
    1, 0, 0, 0,  //
    0, 1, 0, 0,
};
constexpr Matrix<3, 4> kRadarH{
    1, 0, 0, 0,  //
    0, 1, 0, 0,
    0, 0, 1, 0,
};

Matrix<2, 2> position_noise(const Detection& d) {
    return Matrix<2, 2>{
        d.position_sigma.x * d.position_sigma.x, 0,  //
        0, d.position_sigma.y * d.position_sigma.y,
    };
}

Vector<2> position_of(const Detection& d) { return Vector<2>{d.position.x, d.position.y}; }

}  // namespace

Tracker::Tracker(TrackerConfig config) : config_(config) {}

double Tracker::gate_distance(const Track& track, const Detection& d) const {
    // Gate on position only, so camera and radar detections are compared on
    // the same scale (chi-square with 2 degrees of freedom).
    return track.filter.mahalanobis_squared(position_of(d), kPositionH, position_noise(d));
}

void Tracker::update_track(Track& track, const Detection& d) const {
    if (d.sensor == SensorKind::Radar) {
        const Vector<3> z{d.position.x, d.position.y, d.velocity_x};
        const Matrix<3, 3> R{
            d.position_sigma.x * d.position_sigma.x, 0, 0,  //
            0, d.position_sigma.y * d.position_sigma.y, 0,
            0, 0, d.velocity_sigma * d.velocity_sigma,
        };
        track.filter.update(z, kRadarH, R);
        track.seen_by_radar = true;
    } else {
        track.filter.update(position_of(d), kPositionH, position_noise(d));
        track.seen_by_camera = true;
    }
    track.last_update = d.timestamp;
    ++track.hits;
    // Confirm only once the velocity has converged: a track built from a few
    // inconsistent detections has a large velocity variance.
    const double vx_variance = track.filter.covariance()(2, 2);
    if (track.status == TrackStatus::Tentative && track.hits >= config_.hits_to_confirm &&
        vx_variance <= config_.confirm_velocity_sigma * config_.confirm_velocity_sigma) {
        track.status = TrackStatus::Confirmed;
    }
}

void Tracker::start_track(const Detection& d) {
    const double vx = d.sensor == SensorKind::Radar ? d.velocity_x : 0.0;
    const double vx_sigma = d.sensor == SensorKind::Radar ? d.velocity_sigma : config_.initial_velocity_sigma;
    const double vy_sigma = config_.initial_velocity_sigma;
    const KalmanFilter::State x{d.position.x, d.position.y, vx, 0.0};
    const KalmanFilter::Covariance P{
        d.position_sigma.x * d.position_sigma.x, 0, 0, 0,  //
        0, d.position_sigma.y * d.position_sigma.y, 0, 0,
        0, 0, vx_sigma * vx_sigma, 0,
        0, 0, 0, vy_sigma * vy_sigma,
    };
    Track track{next_id_++, TrackStatus::Tentative, KalmanFilter(x, P, config_.acceleration_sigma),
                d.timestamp, d.timestamp, 1, d.sensor == SensorKind::Camera, d.sensor == SensorKind::Radar};
    tracks_.push_back(std::move(track));
}

bool Tracker::velocity_consistent(const Track& track, const Detection& d) const {
    if (d.sensor != SensorKind::Radar) {
        return true;  // the camera does not measure velocity
    }
    // Radar measures velocity directly, so a radar detection whose Doppler
    // speed disagrees with the track is clutter or another object, even when
    // its position fits.
    const double innovation = d.velocity_x - track.velocity().x;
    const double variance = track.filter.covariance()(2, 2) + d.velocity_sigma * d.velocity_sigma;
    return innovation * innovation / variance <= config_.velocity_gate_chi2;
}

void Tracker::associate(std::span<const Detection> batch, TrackStatus status, std::vector<bool>& detection_used) {
    // Candidate pairs inside the gate, closest first.
    std::vector<std::tuple<double, std::size_t, std::size_t>> candidates;  // (d2, track, detection)
    for (std::size_t ti = 0; ti < tracks_.size(); ++ti) {
        if (tracks_[ti].status != status) {
            continue;
        }
        for (std::size_t di = 0; di < batch.size(); ++di) {
            if (detection_used[di]) {
                continue;
            }
            const double d2 = gate_distance(tracks_[ti], batch[di]);
            if (d2 <= config_.gate_chi2 && velocity_consistent(tracks_[ti], batch[di])) {
                candidates.emplace_back(d2, ti, di);
            }
        }
    }
    std::sort(candidates.begin(), candidates.end());

    std::vector<bool> track_used(tracks_.size(), false);
    for (const auto& [d2, ti, di] : candidates) {
        if (track_used[ti] || detection_used[di]) {
            continue;
        }
        track_used[ti] = true;
        detection_used[di] = true;
        update_track(tracks_[ti], batch[di]);
    }
}

void Tracker::process(std::span<const Detection> batch) {
    if (batch.empty()) {
        return;
    }
    const double now = batch.front().timestamp;
    if (now < time_) {
        throw std::invalid_argument("Tracker: detections out of time order");
    }
    time_ = now;

    // 1. Delete stale tracks. Tentative tracks that miss even briefly are
    // usually clutter, so they get a shorter life.
    std::erase_if(tracks_, [&](const Track& t) {
        const double silent = now - t.last_update;
        const double limit =
            t.status == TrackStatus::Confirmed ? config_.max_coast_s : config_.max_coast_s / 3.0;
        return silent > limit;
    });

    // 2. Predict.
    for (Track& t : tracks_) {
        t.filter.predict(now - t.time);
        t.time = now;
    }

    // 3. Associate and update: confirmed tracks pick first. A young track is
    // very uncertain, so its gate is wide and its Mahalanobis distances small;
    // without this order it could steal the detections of an established
    // object.
    std::vector<bool> detection_used(batch.size(), false);
    associate(batch, TrackStatus::Confirmed, detection_used);
    associate(batch, TrackStatus::Tentative, detection_used);

    // 4. New tracks for unmatched detections, unless the detection is only a
    // noisy measurement of a track we already have (outside the 99% gate,
    // but not by much). Without this, every such outlier would spawn a
    // duplicate track of the same car.
    const std::size_t existing = tracks_.size();
    for (std::size_t di = 0; di < batch.size(); ++di) {
        if (detection_used[di]) {
            continue;
        }
        bool near_existing = false;
        for (std::size_t ti = 0; ti < existing && !near_existing; ++ti) {
            near_existing = gate_distance(tracks_[ti], batch[di]) <= config_.spawn_exclusion_chi2;
        }
        if (!near_existing) {
            start_track(batch[di]);
        }
    }

    // 5. Merge duplicates.
    merge_duplicates();
}

void Tracker::merge_duplicates() {
    std::vector<bool> removed(tracks_.size(), false);
    for (std::size_t i = 0; i < tracks_.size(); ++i) {
        for (std::size_t j = i + 1; j < tracks_.size() && !removed[i]; ++j) {
            if (removed[j]) {
                continue;
            }
            Track& a = tracks_[i];
            Track& b = tracks_[j];
            // Distance between the two position estimates, scaled by their
            // combined uncertainty.
            const Vector<2> diff{a.position().x - b.position().x, a.position().y - b.position().y};
            const auto& Pa = a.filter.covariance();
            const auto& Pb = b.filter.covariance();
            const Matrix<2, 2> S{
                Pa(0, 0) + Pb(0, 0), Pa(0, 1) + Pb(0, 1),  //
                Pa(1, 0) + Pb(1, 0), Pa(1, 1) + Pb(1, 1),
            };
            const double d2 = (diff.transposed() * inverse(S) * diff)(0, 0);
            const double dvx = a.velocity().x - b.velocity().x;
            if (d2 > config_.merge_chi2 || std::abs(dvx) > 3.0) {
                continue;
            }
            // Keep the more established track; it inherits the other's history.
            const bool keep_a = a.hits >= b.hits;
            Track& keep = keep_a ? a : b;
            const Track& drop = keep_a ? b : a;
            keep.seen_by_camera = keep.seen_by_camera || drop.seen_by_camera;
            keep.seen_by_radar = keep.seen_by_radar || drop.seen_by_radar;
            keep.last_update = std::max(keep.last_update, drop.last_update);
            if (drop.status == TrackStatus::Confirmed) {
                keep.status = TrackStatus::Confirmed;
            }
            removed[keep_a ? j : i] = true;
        }
    }
    std::size_t index = 0;
    std::erase_if(tracks_, [&](const Track&) { return removed[index++]; });
}

std::vector<const Track*> Tracker::confirmed_tracks() const {
    std::vector<const Track*> out;
    for (const Track& t : tracks_) {
        if (t.status == TrackStatus::Confirmed) {
            out.push_back(&t);
        }
    }
    return out;
}

}  // namespace sf
