
#include "KinematicBicycleModel.h"

#include <cmath>
#include <stdexcept>

KinematicBicycleModel::KinematicBicycleModel(double wheelbase)
    : wheelbase_(wheelbase) {
    if (wheelbase <= 0.0) {
        throw std::invalid_argument("Wheelbase must be positive");
    }
}

BicycleState KinematicBicycleModel::predict(
    const BicycleState& state,
    const BicycleControl& control,
    double dt
) const {
    if (dt <= 0.0) {
        throw std::invalid_argument("Time step must be positive");
    }

    BicycleState next;

    // Midpoint integration (RK2) experiment.
    // Keep steering, acceleration and vehicle parameters unchanged.

    // 1. Calculate heading change over the time step.
    const double deltaPsi =
        (state.speed / wheelbase_) *
        std::tan(control.steering) * dt;

    // 2. Estimate heading halfway through the time step.
    const double midpointPsi =
        state.heading + 0.5 * deltaPsi;

    // 3. Predict X using midpoint heading.
    next.x = state.x
           + state.speed * std::cos(midpointPsi) * dt;

    // 4. Predict Y using midpoint heading.
    next.y = state.y
           + state.speed * std::sin(midpointPsi) * dt;

    // 5. Predict heading.
    next.heading = state.heading + deltaPsi;

    // 6. Predict speed (unchanged).
    next.speed = state.speed + control.acceleration * dt;

    return next;
}
