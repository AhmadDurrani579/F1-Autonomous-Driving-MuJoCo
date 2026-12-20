#pragma once
#include <cmath>
#include <cstdint>

namespace f1 {
struct LiDARAsyncTiming {
    static constexpr double maximumAge = 0.15;
    static constexpr double waitAge = 0.10;
    static constexpr int waitMilliseconds = 100;

    static bool shouldWait(double now, double lastTime, bool valid,
        std::uint64_t sequence, std::uint64_t alreadyWaited) noexcept {
        return valid && sequence != alreadyWaited && std::isfinite(now) &&
            std::isfinite(lastTime) && now - lastTime >= waitAge;
    }

    static bool accept(double now, double scan, double pose,
                       bool previousValid, double previousTime) noexcept {
        constexpr double epsilon = 1e-9;
        return std::isfinite(now) && std::isfinite(scan) && std::isfinite(pose) &&
            std::abs(scan - pose) <= epsilon && scan <= now + epsilon &&
            now - scan <= maximumAge &&
            (!previousValid || scan > previousTime);
    }

    static bool advanceSlot(bool submitted, bool bounded) noexcept {
        return submitted || !bounded;
    }
};
}
