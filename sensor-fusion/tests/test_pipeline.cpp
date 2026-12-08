#include <gtest/gtest.h>

#include <cmath>
#include <optional>

#include "sf/fusion_pipeline.hpp"

using namespace sf;

namespace {

PipelineResult run(const std::string& scenario_name, std::uint32_t seed) {
    const FusionPipeline pipeline(make_default_sensors());
    PipelineOptions options;
    options.seed = seed;
    return pipeline.run(Scenario::by_name(scenario_name), options);
}

std::optional<double> first_time_at(const PipelineResult& r, WarningLevel level) {
    for (const auto& f : r.frames) {
        if (f.warning.level >= level) {
            return f.time;
        }
    }
    return std::nullopt;
}

}  // namespace

TEST(Pipeline, FramesAreInTimeOrder) {
    const auto result = run("cut_in", 1);
    ASSERT_FALSE(result.frames.empty());
    for (std::size_t i = 1; i < result.frames.size(); ++i) {
        ASSERT_LE(result.frames[i - 1].time, result.frames[i].time);
    }
    EXPECT_GT(result.stats.camera_detections, 0u);
    EXPECT_GT(result.stats.radar_detections, 0u);
}

// The sensor threads interleave differently on every run, but the reorder
// buffer makes the output depend only on the seed.
TEST(Pipeline, DeterministicDespiteThreading) {
    const auto a = run("lead_braking", 9);
    const auto b = run("lead_braking", 9);
    ASSERT_EQ(a.frames.size(), b.frames.size());
    for (std::size_t i = 0; i < a.frames.size(); ++i) {
        ASSERT_EQ(a.frames[i].time, b.frames[i].time);
        ASSERT_EQ(a.frames[i].tracks, b.frames[i].tracks);
        ASSERT_EQ(a.frames[i].warning.level, b.frames[i].warning.level);
    }
}

// Run each scenario with many random seeds: the warning logic must behave the
// same way for every noise realization, not just a lucky one.
TEST(Pipeline, LeadBrakingWarnsInTimeForEverySeed) {
    // Ground truth: the gap closes to zero at about t = 5.72 s.
    for (std::uint32_t seed = 1; seed <= 20; ++seed) {
        const auto result = run("lead_braking", seed);
        const auto caution = first_time_at(result, WarningLevel::Caution);
        const auto critical = first_time_at(result, WarningLevel::Critical);
        ASSERT_TRUE(caution) << "seed " << seed;
        ASSERT_TRUE(critical) << "seed " << seed;
        EXPECT_LT(*caution, 4.5) << "seed " << seed;   // > 1.2 s before impact
        EXPECT_LT(*critical, 5.0) << "seed " << seed;  // > 0.7 s before impact
        EXPECT_GT(*caution, 3.0) << "seed " << seed;   // no early false alarm
    }
}

TEST(Pipeline, CutInIsDetectedForEverySeed) {
    for (std::uint32_t seed = 1; seed <= 20; ++seed) {
        const auto result = run("cut_in", seed);
        const auto caution = first_time_at(result, WarningLevel::Caution);
        ASSERT_TRUE(caution) << "seed " << seed;
        EXPECT_LT(*caution, 5.2) << "seed " << seed;
    }
}

TEST(Pipeline, NoFalseAlarmsOnClearRoad) {
    for (std::uint32_t seed = 1; seed <= 20; ++seed) {
        const auto result = run("clear_road", seed);
        EXPECT_FALSE(first_time_at(result, WarningLevel::Caution).has_value()) << "seed " << seed;
    }
}

// One track per real object: no duplicates, no confirmed tracks from clutter.
TEST(Pipeline, OneConfirmedTrackPerVisibleObject) {
    for (std::uint32_t seed = 1; seed <= 10; ++seed) {
        const auto result = run("clear_road", seed);
        const auto& last = result.frames.back();
        EXPECT_EQ(last.tracks.size(), 3u) << "seed " << seed;
        for (const auto& t : last.tracks) {
            EXPECT_TRUE(t.fused) << "seed " << seed;
        }
    }
}

// Fused position must be more accurate than the camera's own range noise.
TEST(Pipeline, FusionBeatsSingleSensorAccuracy) {
    const Scenario scenario = Scenario::by_name("clear_road");
    const auto result = run("clear_road", 4);
    const ScenarioObject& lead = scenario.objects[0];
    double squared_error = 0.0;
    int samples = 0;
    for (const auto& frame : result.frames) {
        if (frame.time < 1.0) {
            continue;  // let the tracks settle
        }
        const auto truth = lead.state_at(frame.time);
        // The track nearest to the lead car's true position.
        double best = 4.0;  // within 2 m
        double best_dx = 0.0;
        for (const auto& t : frame.tracks) {
            const double dx = t.position.x - truth.position.x;
            const double dy = t.position.y - truth.position.y;
            if (dx * dx + dy * dy < best) {
                best = dx * dx + dy * dy;
                best_dx = dx;
            }
        }
        if (best < 4.0) {
            squared_error += best_dx * best_dx;
            ++samples;
        }
    }
    ASSERT_GT(samples, 100);
    const double rmse = std::sqrt(squared_error / samples);
    const double camera_range_sigma_at_35m = 0.3 + 0.02 * 35.0;
    EXPECT_LT(rmse, camera_range_sigma_at_35m / 2.0);
}
