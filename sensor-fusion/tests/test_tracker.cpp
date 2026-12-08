#include <gtest/gtest.h>

#include <vector>

#include "sf/collision_warning.hpp"
#include "sf/scenario.hpp"
#include "sf/tracker.hpp"

using namespace sf;

namespace {

Detection camera(double t, double x, double y) {
    Detection d;
    d.sensor = SensorKind::Camera;
    d.timestamp = t;
    d.position = {x, y};
    d.position_sigma = {0.5, 0.15};
    return d;
}

Detection radar(double t, double x, double y, double vx) {
    Detection d;
    d.sensor = SensorKind::Radar;
    d.timestamp = t;
    d.position = {x, y};
    d.velocity_x = vx;
    d.position_sigma = {0.25, 0.6};
    d.velocity_sigma = 0.2;
    return d;
}

}  // namespace

TEST(Tracker, ConfirmsAfterEnoughHits) {
    Tracker tracker;
    for (int k = 0; k < 2; ++k) {
        const std::vector<Detection> batch{radar(k * 0.05, 20.0 - k * 0.25, 0.0, -5.0)};
        tracker.process(batch);
    }
    EXPECT_TRUE(tracker.confirmed_tracks().empty());
    const std::vector<Detection> third{radar(0.1, 19.5, 0.0, -5.0)};
    tracker.process(third);
    ASSERT_EQ(tracker.confirmed_tracks().size(), 1u);
    EXPECT_EQ(tracker.tracks().size(), 1u);  // same object, one track
}

TEST(Tracker, CameraOnlyTrackConfirmsOnceVelocityConverges) {
    // The camera does not measure speed, so three hits are not enough: the
    // track must first observe the motion for a while.
    Tracker tracker;
    int confirmed_after = -1;
    for (int k = 0; k < 30 && confirmed_after < 0; ++k) {
        const std::vector<Detection> batch{camera(k * 0.033, 20.0, 0.0)};
        tracker.process(batch);
        if (!tracker.confirmed_tracks().empty()) {
            confirmed_after = k + 1;
        }
    }
    EXPECT_GT(confirmed_after, 3);
    EXPECT_LT(confirmed_after, 30);
}

TEST(Tracker, SeparatesTwoObjects) {
    Tracker tracker;
    for (int k = 0; k < 10; ++k) {
        const double t = k * 0.05;
        const std::vector<Detection> cam{camera(t, 20.0, 0.0), camera(t, 30.0, 3.5)};
        const std::vector<Detection> rad{radar(t, 20.0, 0.0, 0.0), radar(t, 30.0, 3.5, 0.0)};
        tracker.process(cam);
        tracker.process(rad);
    }
    EXPECT_EQ(tracker.confirmed_tracks().size(), 2u);
    EXPECT_EQ(tracker.tracks().size(), 2u);
}

TEST(Tracker, FusesCameraAndRadarIntoOneTrack) {
    Tracker tracker;
    for (int k = 0; k < 10; ++k) {
        const double t = k * 0.05;
        const double x = 30.0 - 5.0 * t;
        const std::vector<Detection> cam{camera(t, x, 0.1)};
        const std::vector<Detection> rad{radar(t, x + 0.1, -0.2, -5.0)};
        tracker.process(cam);
        tracker.process(rad);
    }
    const auto confirmed = tracker.confirmed_tracks();
    ASSERT_EQ(confirmed.size(), 1u);
    EXPECT_TRUE(confirmed[0]->seen_by_camera);
    EXPECT_TRUE(confirmed[0]->seen_by_radar);
    EXPECT_NEAR(confirmed[0]->velocity().x, -5.0, 0.3);  // velocity comes from the radar
}

TEST(Tracker, DeletesTracksThatStopBeingSeen) {
    Tracker tracker;
    for (int k = 0; k < 5; ++k) {
        const std::vector<Detection> batch{camera(k * 0.05, 20.0, 0.0)};
        tracker.process(batch);
    }
    ASSERT_EQ(tracker.tracks().size(), 1u);
    const std::vector<Detection> elsewhere{camera(2.0, 60.0, -3.5)};
    tracker.process(elsewhere);  // 1.8 s later: the first track has coasted too long
    ASSERT_EQ(tracker.tracks().size(), 1u);
    EXPECT_EQ(tracker.tracks()[0].position().x, 60.0);
}

TEST(Tracker, RejectsOutOfOrderBatches) {
    Tracker tracker;
    const std::vector<Detection> later{camera(1.0, 20.0, 0.0)};
    const std::vector<Detection> earlier{camera(0.5, 20.0, 0.0)};
    tracker.process(later);
    EXPECT_THROW(tracker.process(earlier), std::invalid_argument);
}

TEST(Scenario, ClosedFormMotion) {
    ScenarioObject car{1, "car", {{40.0, 0.0}, {0.0, 0.0}}, {{2.0, 5.0, -6.0, 0.0}}};
    EXPECT_DOUBLE_EQ(car.state_at(1.0).position.x, 40.0);
    EXPECT_DOUBLE_EQ(car.state_at(5.0).position.x, 40.0 - 0.5 * 6.0 * 9.0);
    EXPECT_DOUBLE_EQ(car.state_at(5.0).velocity.x, -18.0);
    EXPECT_DOUBLE_EQ(car.state_at(6.0).position.x, 13.0 - 18.0);

    ScenarioObject lane_change{2, "car", {{20.0, 3.5}, {0.0, 0.0}}, {{1.0, 3.5, 0.0, -1.4}}};
    EXPECT_DOUBLE_EQ(lane_change.state_at(2.0).velocity.y, -1.4);
    EXPECT_NEAR(lane_change.state_at(4.0).position.y, 0.0, 1e-12);
    EXPECT_DOUBLE_EQ(lane_change.state_at(4.0).velocity.y, 0.0);
}

namespace {

Track make_track(std::uint32_t id, double x, double y, double vx, double vy) {
    KalmanFilter kf(KalmanFilter::State{x, y, vx, vy}, KalmanFilter::Covariance::identity(), 1.0);
    return Track{id, TrackStatus::Confirmed, kf, 0.0, 0.0, 5, true, true};
}

}  // namespace

TEST(CollisionWarning, TimeToCollisionLevels) {
    const CollisionWarning fcw;
    const Track far = make_track(1, 50.0, 0.0, -10.0, 0.0);    // 5 s
    const Track soon = make_track(2, 20.0, 0.0, -10.0, 0.0);   // 2 s
    const Track urgent = make_track(3, 10.0, 0.0, -10.0, 0.0); // 1 s
    EXPECT_EQ(fcw.evaluate({&far}).level, WarningLevel::None);
    EXPECT_EQ(fcw.evaluate({&far, &soon}).level, WarningLevel::Caution);
    const Warning w = fcw.evaluate({&far, &soon, &urgent});
    EXPECT_EQ(w.level, WarningLevel::Critical);
    EXPECT_EQ(w.track_id, 3u);
    EXPECT_DOUBLE_EQ(w.ttc, 1.0);
}

TEST(CollisionWarning, IgnoresOtherLanesAndOpeningGaps) {
    const CollisionWarning fcw;
    const Track left_lane = make_track(1, 10.0, 3.5, -10.0, 0.0);
    const Track pulling_away = make_track(2, 10.0, 0.0, 2.0, 0.0);
    EXPECT_EQ(fcw.evaluate({&left_lane, &pulling_away}).level, WarningLevel::None);
}

TEST(CollisionWarning, AnticipatesCutIn) {
    const CollisionWarning fcw;
    // Still in the next lane, but moving toward ours fast enough to arrive in time.
    const Track cutting_in = make_track(1, 15.0, 3.0, -8.0, -1.5);
    EXPECT_NE(fcw.evaluate({&cutting_in}).level, WarningLevel::None);
}
