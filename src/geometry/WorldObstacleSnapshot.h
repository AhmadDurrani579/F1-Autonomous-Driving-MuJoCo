#pragma once

#include "WorldObstacleGeometry.h"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace f1 {

struct WorldObstacleSnapshot {

    static constexpr std::size_t kMaxObstacles = 1024;

    std::array<
        WorldObstacleGeometry,
        kMaxObstacles
    > obstacles{};

    double timestamp = 0.0;

    std::uint64_t scanSequence = 0;

    std::size_t inputClusterCount = 0;
    std::size_t obstacleCount = 0;
    std::size_t rejectedCount = 0;
    std::size_t overflowCount = 0;

    double processingMs = 0.0;

    bool valid = false;
    bool complete = false;

    void clear() noexcept {

        timestamp = 0.0;
        scanSequence = 0;

        inputClusterCount = 0;
        obstacleCount = 0;
        rejectedCount = 0;
        overflowCount = 0;

        processingMs = 0.0;

        valid = false;
        complete = false;
    }

    bool isFresh(
        double simulationTime,
        double maxAge = 0.15
    ) const noexcept {

        const double age =
            simulationTime - timestamp;

        return valid &&
               scanSequence != 0 &&
               std::isfinite(age) &&
               std::isfinite(maxAge) &&
               maxAge >= 0.0 &&
               age >= -1e-9 &&
               age <= maxAge;
    }

    bool isCompleteAndFresh(
        double simulationTime,
        double maxAge = 0.15
    ) const noexcept {

        return complete &&
               isFresh(simulationTime, maxAge);
    }
};

}  // namespace f1
