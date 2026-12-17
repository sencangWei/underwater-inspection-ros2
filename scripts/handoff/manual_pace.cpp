// Only loaded in the manual Stonefish process. Its clock scales absolute
// microseconds, so preserve continuity when switching rates on the physics thread.
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <dlfcn.h>
#include <unistd.h>

namespace sf {
class ROS2SimulationManager {
public:
    std::uint64_t GetSimulationClock() const;
};
std::uint64_t ROS2SimulationManager::GetSimulationClock() const {
    using Clock = std::uint64_t (*)(const ROS2SimulationManager*);
    using Set = void (*)(const ROS2SimulationManager*, double);
    static auto clock = reinterpret_cast<Clock>(dlsym(RTLD_NEXT, "_ZNK2sf21ROS2SimulationManager18GetSimulationClockEv"));
    static auto set = reinterpret_cast<Set>(dlsym(RTLD_NEXT, "_ZN2sf17SimulationManager17SetRealtimeFactorEd"));
    if (!clock || !set) std::abort();
    static std::uint64_t offset = 0;
    static unsigned checks = 0;
    const auto now = clock(this);
    if (!offset && ++checks % 40 == 0 && access("/manual/state", F_OK) == 0) {
        set(this, 1.0);
        offset = clock(this) - now;
        std::fprintf(stderr, "Manual Stonefish pace 0.5 -> 1.0 after pilot ready\n");
        return now;
    }
    return now - offset;
}
}
