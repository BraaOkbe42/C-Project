# C++ Projects

Four C++20 projects around the problems autonomous-driving software deals with: sensor fusion, concurrency, memory management and path planning. Each one builds with CMake, compiles with strict warnings (`-Wall -Wextra -Wpedantic -Wconversion -Werror`), and is covered by GoogleTest unit tests that CI runs on GCC and Clang, under AddressSanitizer, UndefinedBehaviorSanitizer and ThreadSanitizer.

| Project | What it is | C++ concepts |
| --- | --- | --- |
| [sensor-fusion](sensor-fusion/) | Camera + radar fusion with a Kalman filter, multi-object tracking and forward collision warning, fed by sensor threads | Templates with compile-time dimensions, polymorphism, multithreading, producer/consumer queue |
| [thread-pool](thread-pool/) | Thread pool with futures and priorities, a timer scheduler and a dependency-graph executor | `std::thread`, mutexes, condition variables, type erasure, RAII |
| [containers](containers/) | `Vector`, open-addressing `HashMap` and a lock-free SPSC ring buffer | Manual memory management, placement new, move semantics, exception safety, atomics and memory ordering |
| [route-planner](route-planner/) | Dijkstra and A* over a road network, with a spatial index to snap positions to the map | Graph algorithms, cache-friendly data layout (CSR), `std::span`, parsing with error reporting |

## Build and test

Requires CMake 3.20+ and a C++20 compiler (GCC 11+ or Clang 14+). GoogleTest is downloaded by CMake.

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure
```

Sanitizer builds:

```bash
cmake -S . -B build-asan -DCMAKE_BUILD_TYPE=Debug -DCPP_PROJECTS_SANITIZE=ON   # ASan + UBSan
cmake -S . -B build-tsan -DCMAKE_BUILD_TYPE=Debug -DCPP_PROJECTS_TSAN=ON       # ThreadSanitizer
```

## Try it

```bash
./build/sensor-fusion/simulate lead_braking      # also: cut_in, clear_road, --list
./build/thread-pool/build_pipeline
./build/route-planner/route_cli route-planner/maps/sample_city.txt 0 0 1500 1000
./build/route-planner/route_benchmark
./build/containers/containers_benchmark
```

## Repository layout

```
CMakeLists.txt            top-level build, warnings and sanitizer options
cmake/                    shared CMake helpers
.github/workflows/ci.yml  GCC, Clang, ASan/UBSan and TSan jobs
<project>/include/        public headers
<project>/src/            implementation
<project>/tests/          GoogleTest unit tests
<project>/apps|examples/  command-line programs
```
