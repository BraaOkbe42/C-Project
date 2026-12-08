// Runs a driving scenario through the camera + radar fusion pipeline and
// prints when forward-collision warnings fire.
//
//   simulate [scenario] [--seed N] [--realtime] [--csv out.csv]
//   simulate --list

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <fstream>
#include <string>
#include <string_view>

#include "sf/fusion_pipeline.hpp"

namespace {

void write_csv(const std::string& path, const sf::Scenario& scenario, const sf::PipelineResult& result) {
    std::ofstream out(path);
    out << "time,sensor,track_id,x,y,vx,vy,fused,truth_id,truth_x,truth_y,warning,ttc\n";
    for (const auto& frame : result.frames) {
        for (const auto& t : frame.tracks) {
            // Match each track to the nearest ground-truth object for evaluation.
            const sf::ScenarioObject* best = nullptr;
            double best_d = 1e9;
            sf::ObjectState best_state;
            for (const auto& obj : scenario.objects) {
                const auto s = obj.state_at(frame.time);
                const double d = std::hypot(s.position.x - t.position.x, s.position.y - t.position.y);
                if (d < best_d) {
                    best_d = d;
                    best = &obj;
                    best_state = s;
                }
            }
            out << frame.time << ',' << sf::to_string(frame.sensor) << ',' << t.id << ',' << t.position.x
                << ',' << t.position.y << ',' << t.velocity.x << ',' << t.velocity.y << ',' << t.fused << ','
                << (best ? best->id : 0) << ',' << best_state.position.x << ',' << best_state.position.y << ','
                << sf::to_string(frame.warning.level) << ',' << frame.warning.ttc << '\n';
        }
    }
}

}  // namespace

int main(int argc, char** argv) {
    std::string name = "lead_braking";
    std::string csv_path;
    sf::PipelineOptions options;
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg = argv[i];
        if (arg == "--list") {
            for (const auto& n : sf::Scenario::names()) {
                std::printf("%-14s %s\n", n.c_str(), sf::Scenario::by_name(n).description.c_str());
            }
            return 0;
        }
        if (arg == "--seed" && i + 1 < argc) {
            options.seed = static_cast<std::uint32_t>(std::stoul(argv[++i]));
        } else if (arg == "--realtime") {
            options.realtime = true;
        } else if (arg == "--csv" && i + 1 < argc) {
            csv_path = argv[++i];
        } else if (!arg.starts_with("--")) {
            name = arg;
        } else {
            std::fprintf(stderr, "unknown option %s\n", argv[i]);
            return 2;
        }
    }

    try {
        const sf::Scenario scenario = sf::Scenario::by_name(name);
        const sf::FusionPipeline pipeline(sf::make_default_sensors());
        const sf::PipelineResult result = pipeline.run(scenario, options);

        std::printf("scenario: %s\n  %s\n\n", scenario.name.c_str(), scenario.description.c_str());
        sf::WarningLevel previous = sf::WarningLevel::None;
        for (const auto& frame : result.frames) {
            if (frame.warning.level != previous) {
                if (frame.warning.level == sf::WarningLevel::None) {
                    std::printf("t=%5.2f s  warning cleared\n", frame.time);
                } else {
                    std::printf("t=%5.2f s  %-8s track %u, time to collision %.2f s\n", frame.time,
                                std::string(sf::to_string(frame.warning.level)).c_str(), frame.warning.track_id,
                                frame.warning.ttc);
                }
                previous = frame.warning.level;
            }
        }
        if (previous == sf::WarningLevel::None) {
            std::printf("no active warning at end of scenario\n");
        }

        const auto& last = result.frames.back();
        std::printf("\nconfirmed tracks at t=%.2f s:\n", last.time);
        for (const auto& t : last.tracks) {
            std::printf("  #%-3u x=%6.1f m  y=%5.1f m  vx=%6.1f m/s  %s\n", t.id, t.position.x, t.position.y,
                        t.velocity.x, t.fused ? "camera+radar" : "single sensor");
        }
        std::printf("\n%zu frames, %zu camera + %zu radar detections, reorder buffer peak %zu\n",
                    result.frames.size(), result.stats.camera_detections, result.stats.radar_detections,
                    result.stats.max_reorder_buffer);

        if (!csv_path.empty()) {
            write_csv(csv_path, scenario, result);
            std::printf("wrote %s\n", csv_path.c_str());
        }
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "error: %s\n", e.what());
        return 1;
    }
}
