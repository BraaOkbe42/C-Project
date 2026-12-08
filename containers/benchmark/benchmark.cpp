// Compares ds::Vector and ds::HashMap with their std counterparts.
// Build in Release mode: cmake --build build --target containers_benchmark

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <random>
#include <unordered_map>
#include <vector>

#include "ds/hash_map.hpp"
#include "ds/vector.hpp"

namespace {

template <typename F>
double time_ms(F&& f) {
    const auto start = std::chrono::steady_clock::now();
    f();
    const auto end = std::chrono::steady_clock::now();
    return std::chrono::duration<double, std::milli>(end - start).count();
}

// Prevents the optimizer from deleting work whose result is unused.
volatile std::uint64_t g_sink = 0;

template <typename Vec>
double bench_vector(std::size_t n) {
    return time_ms([n] {
        Vec v;
        for (std::size_t i = 0; i < n; ++i) {
            v.push_back(i);
        }
        std::uint64_t sum = 0;
        for (auto x : v) {
            sum += x;
        }
        g_sink = g_sink + sum;
    });
}

template <typename Map>
double bench_map(const std::vector<std::uint64_t>& keys) {
    return time_ms([&keys] {
        Map m;
        for (auto k : keys) {
            m[k] = k;
        }
        std::uint64_t hits = 0;
        for (auto k : keys) {
            hits += m.find(k) != m.end() ? 1U : 0U;
        }
        for (std::size_t i = 0; i < keys.size(); i += 2) {
            m.erase(keys[i]);
        }
        g_sink = g_sink + hits + m.size();
    });
}

}  // namespace

int main() {
    constexpr std::size_t kVectorSize = 10'000'000;
    constexpr std::size_t kMapSize = 1'000'000;

    std::printf("push_back + iterate, %zu elements\n", kVectorSize);
    std::printf("  std::vector     %8.2f ms\n", bench_vector<std::vector<std::uint64_t>>(kVectorSize));
    std::printf("  ds::Vector      %8.2f ms\n", bench_vector<ds::Vector<std::uint64_t>>(kVectorSize));

    std::mt19937_64 rng(7);
    std::vector<std::uint64_t> keys(kMapSize);
    for (auto& k : keys) {
        k = rng();
    }
    std::printf("insert + find + erase, %zu random keys\n", kMapSize);
    std::printf("  std::unordered_map %8.2f ms\n",
                bench_map<std::unordered_map<std::uint64_t, std::uint64_t>>(keys));
    std::printf("  ds::HashMap        %8.2f ms\n",
                bench_map<ds::HashMap<std::uint64_t, std::uint64_t>>(keys));
    return 0;
}
