#pragma once

#include "LocalAvoidanceTrajectory.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace f1 {

struct AvoidanceProjection {
    double progress = 0.0;
    double distance = std::numeric_limits<double>::infinity();
    std::size_t segment = 0;
    bool valid = false;
};

inline AvoidanceProjection projectAvoidancePath(
    const LocalAvoidanceTrajectory& path,
    double x,
    double y
) noexcept {

    AvoidanceProjection result{};

    if (!path.valid || path.pointCount < 2 ||
        !std::isfinite(x) || !std::isfinite(y)) {
        return result;
    }

    for (std::size_t i = 0; i + 1 < path.pointCount; ++i) {

        const auto& a = path.points[i];
        const auto& b = path.points[i + 1];

        const double dx = b.x - a.x;
        const double dy = b.y - a.y;
        const double length2 = dx * dx + dy * dy;

        if (length2 <= 1e-12) continue;

        const double u = std::clamp(
            ((x - a.x) * dx + (y - a.y) * dy) / length2,
            0.0, 1.0
        );

        const double distance = std::hypot(
            x - (a.x + u * dx),
            y - (a.y + u * dy)
        );

        if (distance < result.distance) {

            result.distance = distance;

            result.progress = a.arcLength +
                u * (b.arcLength - a.arcLength);

            result.segment = i;
            result.valid = true;
        }
    }

    return result;
}

inline AvoidancePathPoint sampleAvoidancePath(
    const LocalAvoidanceTrajectory& path,
    double progress
) noexcept {

    if (!path.valid || path.pointCount < 2) {
        return {};
    }

    const auto& last = path.points[path.pointCount - 1];

    // Straight continuation for MPC lookahead during
    // the final reference handover.

    if (progress >= last.arcLength) {

        auto result = last;

        const double extra = progress - last.arcLength;

        result.x += extra * std::cos(last.heading);
        result.y += extra * std::sin(last.heading);

        return result;
    }

    progress = std::max(0.0, progress);

    for (std::size_t i = 0; i + 1 < path.pointCount; ++i) {

        const auto& a = path.points[i];
        const auto& b = path.points[i + 1];

        if (progress > b.arcLength) continue;

        const double length = b.arcLength - a.arcLength;

        const double u = length > 1e-12
            ? std::clamp((progress - a.arcLength) / length, 0.0, 1.0)
            : 0.0;

        auto result = a;

        result.x = a.x + u * (b.x - a.x);
        result.y = a.y + u * (b.y - a.y);

        result.heading = a.heading + u * std::remainder(
            b.heading - a.heading,
            6.28318530717958647692
        );

        result.arcLength = progress;

        return result;
    }

    return last;
}

} // namespace f1
