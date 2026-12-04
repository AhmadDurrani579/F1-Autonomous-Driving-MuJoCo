#include "DynamicBicycleModel.h"

#include <cmath>
#include <stdexcept>

namespace {

struct StateDerivative {
    double x;
    double y;
    double heading;
    double vx;
    double vy;
    double yawRate;
};

void validateParameters(const DynamicBicycleParameters& p) {
    if (!std::isfinite(p.mass) || p.mass <= 0.0 ||
        !std::isfinite(p.yawInertia) || p.yawInertia <= 0.0 ||
        !std::isfinite(p.frontAxleDistance) ||
        p.frontAxleDistance <= 0.0 ||
        !std::isfinite(p.rearAxleDistance) ||
        p.rearAxleDistance <= 0.0 ||
        !std::isfinite(p.frontCorneringStiffness) ||
        p.frontCorneringStiffness <= 0.0 ||
        !std::isfinite(p.rearCorneringStiffness) ||
        p.rearCorneringStiffness <= 0.0) {
        throw std::invalid_argument(
            "Invalid dynamic bicycle parameters"
        );
    }
}

StateDerivative derivative(
    const DynamicBicycleState& s,
    const DynamicBicycleControl& u,
    const DynamicBicycleParameters& p
) {
    // The linear tyre model is intended for forward motion.
    if (s.vx < 0.5) {
        throw std::domain_error(
            "Dynamic model requires vx >= 0.5 m/s"
        );
    }

    const double delta = u.steering;

    // Tyre slip angles.
    const double alphaFront =
        delta - std::atan2(
            s.vy + p.frontAxleDistance * s.yawRate,
            s.vx
        );

    const double alphaRear =
        -std::atan2(
            s.vy - p.rearAxleDistance * s.yawRate,
            s.vx
        );

    // Linear lateral tyre forces.
    const double FyFront =
        p.frontCorneringStiffness * alphaFront;

    const double FyRear =
        p.rearCorneringStiffness * alphaRear;

    StateDerivative d{};

    // Global position.
    d.x =
        s.vx * std::cos(s.heading) -
        s.vy * std::sin(s.heading);

    d.y =
        s.vx * std::sin(s.heading) +
        s.vy * std::cos(s.heading);

    d.heading = s.yawRate;

    // Body-frame longitudinal dynamics.
    d.vx =
        u.acceleration +
        s.yawRate * s.vy -
        FyFront * std::sin(delta) / p.mass;

    // Body-frame lateral dynamics.
    d.vy =
        (FyFront * std::cos(delta) + FyRear) / p.mass -
        s.yawRate * s.vx;

    // Yaw dynamics.
    d.yawRate =
        (p.frontAxleDistance * FyFront * std::cos(delta) -
         p.rearAxleDistance * FyRear) / p.yawInertia;

    return d;
}

DynamicBicycleState advance(
    const DynamicBicycleState& s,
    const StateDerivative& d,
    double dt
) {
    DynamicBicycleState next;

    next.x = s.x + d.x * dt;
    next.y = s.y + d.y * dt;
    next.heading = s.heading + d.heading * dt;
    next.vx = s.vx + d.vx * dt;
    next.vy = s.vy + d.vy * dt;
    next.yawRate = s.yawRate + d.yawRate * dt;

    return next;
}

} // namespace

DynamicBicycleModel::DynamicBicycleModel(
    const DynamicBicycleParameters& parameters
) : parameters_(parameters) {
    validateParameters(parameters_);
}

DynamicBicycleState DynamicBicycleModel::predict(
    const DynamicBicycleState& state,
    const DynamicBicycleControl& control,
    double dt
) const {
    if (!std::isfinite(dt) || dt <= 0.0 ||
        !std::isfinite(control.steering) ||
        !std::isfinite(control.acceleration) ||
        !std::isfinite(state.x) ||
        !std::isfinite(state.y) ||
        !std::isfinite(state.heading) ||
        !std::isfinite(state.vx) ||
        !std::isfinite(state.vy) ||
        !std::isfinite(state.yawRate)) {
        throw std::invalid_argument(
            "Invalid dynamic bicycle prediction input"
        );
    }

    // Maximum internal integration step: 5 ms.
    constexpr double maxSubstep = 0.005;

    const int steps = static_cast<int>(
        std::ceil(dt / maxSubstep)
    );

    const double h = dt / steps;

    DynamicBicycleState current = state;

    for (int i = 0; i < steps; ++i) {

        // RK2 midpoint integration.
        const StateDerivative k1 =
            derivative(current, control, parameters_);

        const DynamicBicycleState midpoint =
            advance(current, k1, 0.5 * h);

        const StateDerivative k2 =
            derivative(midpoint, control, parameters_);

        current = advance(current, k2, h);
    }

    return current;
}
