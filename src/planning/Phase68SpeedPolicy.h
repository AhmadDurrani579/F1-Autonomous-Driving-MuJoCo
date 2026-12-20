#pragma once
#include "../models/BrakingDistanceModel.h"
#include <algorithm>
#include <cmath>

namespace f1 {
struct Phase68SpeedPolicy {
    // Conservative first live release. Geometry is still generated for
    // full approach speed; the MPC target is reduced only after selection.
    static double manoeuvreSpeed(double cruise, double approach,
                                 double gap) noexcept {
        if (!std::isfinite(cruise) || !std::isfinite(approach) ||
            !std::isfinite(gap) || cruise < 5.0 || cruise > 15.0 ||
            approach < 0.0 || approach > cruise + 0.5) return 0.0;
        const auto emergency = BrakingDistanceModel::estimate(
            approach, BrakingMode::Emergency);
        if (!emergency.valid || gap < emergency.requiredDistance) return 0.0;
        // Allow the normal low-speed path to remain unchanged. For faster
        // approaches, request a slower pass and nominal speed on handover.
        const double desired = std::clamp(cruise * (2.0/3.0), 5.0, 10.0);
        return std::min(cruise, desired);
    }
};
}
