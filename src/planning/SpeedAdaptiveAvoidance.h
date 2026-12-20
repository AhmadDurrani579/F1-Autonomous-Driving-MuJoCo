#pragma once
#include "LocalAvoidanceTrajectory.h"
#include "../models/BrakingDistanceModel.h"
#include <limits>

namespace f1 {

struct AdaptiveAvoidanceEnvelope {
    double speed = 0.0;
    double transition = 0.0;
    double corridorLookahead = 0.0;
    double minimumDistance = 0.0;
    double maximumDistance = 0.0;
    bool valid = false;
};

class SpeedAdaptiveAvoidance {
public:
    // Planning bounds, not measured lateral tyre limits.
    static AdaptiveAvoidanceEnvelope envelope(double speed) noexcept {
        AdaptiveAvoidanceEnvelope out{};
        if (!std::isfinite(speed) || speed < 0.5 || speed > 40.0) return out;
        constexpr double offset = 3.2, wheelbase = 3.6;
        const double curvatureNumerator = 5.773502691896258 * offset;
        const double lateralLength = speed * std::sqrt(curvatureNumerator / 3.0);
        // Conservative curvature derivative bound:
        // |k'| <= |y'''| + 3 |y'| |y''|^2, where |y'| <= 1.875 d/L.
        double length = std::max(14.0, lateralLength);
        // Keep the empirically validated Phase 66 low-speed shape.
        while (speed > 5.5 && wheelbase * speed *
            (60.0 * offset / std::pow(length, 3) +
             3.0 * 1.875 * offset * curvatureNumerator * curvatureNumerator /
                 std::pow(length, 5)) > 0.4) {
            length += 0.25;
        }
        const auto normal = BrakingDistanceModel::estimate(speed, BrakingMode::Normal);
        out.speed = speed;
        out.transition = length;
        out.corridorLookahead = std::max(16.0, 1.25 * speed + 6.0);
        out.minimumDistance = std::max(14.0, length);
        // Try before the straight-stop threshold, not after it.
        out.maximumDistance = std::max(22.0, std::max(length + 8.0,
                                                     normal.requiredDistance + 5.0));
        out.valid = normal.valid && std::isfinite(out.maximumDistance);
        return out;
    }

    static AvoidancePathRequest request(double x, double y, double heading,
        double distance, const AdaptiveAvoidanceEnvelope& envelope,
        bool delayedEntry = false) noexcept {
        AvoidancePathRequest r{};
        r.x = x; r.y = y; r.heading = heading;
        r.lateralOffset = 3.2;
        r.entryLength = r.returnLength = envelope.transition;
        // Finish the lane change at least 5m before the obstacle's
        // reported near edge measured from the vehicle front.
        // Maintain the full-speed entry/return curvature bounds.
        if (delayedEntry) {
            r.approachLength = std::max(0.0, distance-r.entryLength-5.0);
        }
        r.passingLength = std::max(8.0,
            distance + 8.85 - r.approachLength - r.entryLength);
        // Preserve 25 cm at low speed; reserve space for endpoint extension.
        // Validator inflates the occupancy using actual sample spacing.
        r.sampleSpacing = std::max(0.25,
            (r.approachLength + r.entryLength + r.passingLength + r.returnLength +
             envelope.corridorLookahead) / 245.0);
        return r;
    }
};
}
