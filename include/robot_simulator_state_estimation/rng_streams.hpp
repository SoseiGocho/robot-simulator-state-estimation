#ifndef ROBOT_SIMULATOR_STATE_ESTIMATION_RNG_STREAMS_HPP
#define ROBOT_SIMULATOR_STATE_ESTIMATION_RNG_STREAMS_HPP

#include <cstdint>
#include <map>
#include <random>
#include <string>
#include <string_view>

namespace robot_simulator_state_estimation {

// FNV-1a 64-bit hash. Used instead of std::hash<std::string>, whose output
// is implementation-defined and would make derived seeds non-reproducible.
constexpr std::uint64_t fnv1a64(std::string_view s) {
    std::uint64_t h = 0xcbf29ce484222325ull;
    for (char c : s) {
        h ^= static_cast<std::uint8_t>(c);
        h *= 0x100000001b3ull;
    }
    return h;
}

constexpr std::uint64_t splitmix64(std::uint64_t x) {
    x += 0x9e3779b97f4a7c15ull;
    x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ull;
    x = (x ^ (x >> 27)) * 0x94d049bb133111ebull;
    return x ^ (x >> 31);
}

// Deterministic per-name seed: splitmix64(master ^ fnv1a64(name)), truncated
// to uint32. Fixed algorithm so saved seeds stay reproducible across
// compiler/stdlib versions.
inline std::uint32_t derive_stream_seed(std::uint32_t master_seed, std::string_view name) {
    return static_cast<std::uint32_t>(splitmix64(master_seed ^ fnv1a64(name)));
}

// Set of named RNG streams derived from one master seed. Each name maps to
// its own std::mt19937, created lazily on first use. ExperimentRunner is the
// sole owner.
class RngStreams {
public:
    explicit RngStreams(std::uint32_t master_seed) : master_seed_(master_seed) {}

    // Returns the stream for `name`, creating it on first use. The reference
    // stays valid across later stream() calls (std::map nodes are stable).
    std::mt19937& stream(std::string_view name) {
        return streams_
            .emplace(std::string(name), derive_stream_seed(master_seed_, name))
            .first->second;
    }

private:
    std::uint32_t master_seed_;
    std::map<std::string, std::mt19937> streams_;
};

namespace rng_stream_names {
// Process noise (full names)
inline constexpr std::string_view process_x = "simulator.process.x";
inline constexpr std::string_view process_y = "simulator.process.y";
inline constexpr std::string_view process_theta = "simulator.process.theta";
// GPS observation noise (component type x axis, full names). The set of
// valid types is closed statically by config.cpp validation and the factory
// switch, so all names are enumerated here; no runtime string composition.
inline constexpr std::string_view gps_gaussian_x = "sensor.gps.noise.gaussian.x";
inline constexpr std::string_view gps_gaussian_y = "sensor.gps.noise.gaussian.y";
inline constexpr std::string_view gps_uniform_x = "sensor.gps.noise.uniform.x";
inline constexpr std::string_view gps_uniform_y = "sensor.gps.noise.uniform.y";
inline constexpr std::string_view gps_spike_x = "sensor.gps.noise.spike.x";
inline constexpr std::string_view gps_spike_y = "sensor.gps.noise.spike.y";
}  // namespace rng_stream_names

}  // namespace robot_simulator_state_estimation

#endif  // ROBOT_SIMULATOR_STATE_ESTIMATION_RNG_STREAMS_HPP