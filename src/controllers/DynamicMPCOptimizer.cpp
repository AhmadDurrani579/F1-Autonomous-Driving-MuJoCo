#include "DynamicMPCOptimizer.h"
#include "SteeringSecondOrder.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <utility>

namespace {

using casadi::MX;
using casadi::DM;
using casadi::DMDict;
using casadi::MXDict;

constexpr int NX = 6;
constexpr int NU = 2;

bool finiteState(const DynamicBicycleState& s) {
    return std::isfinite(s.x) &&
           std::isfinite(s.y) &&
           std::isfinite(s.heading) &&
           std::isfinite(s.vx) &&
           std::isfinite(s.vy) &&
           std::isfinite(s.yawRate);
}

MX derivative(
    const MX& s,
    const MX& steering,
    const MX& acceleration,
    const DynamicBicycleParameters& p
) {
    MX psi = s(2);
    MX vx = s(3);
    MX vy = s(4);
    MX r = s(5);

    // Same linear slip-angle tyre-force equations
    // as the calibrated standalone dynamic model.
    MX alphaF = steering -
        atan2(vy + p.frontAxleDistance * r, vx);

    MX alphaR =
        -atan2(vy - p.rearAxleDistance * r, vx);

    MX fyf = p.frontCorneringStiffness * alphaF;
    MX fyr = p.rearCorneringStiffness * alphaR;

    MX dx = vx * cos(psi) - vy * sin(psi);
    MX dy = vx * sin(psi) + vy * cos(psi);

    MX dvx = acceleration + r * vy -
        fyf * sin(steering) / p.mass;

    MX dvy =
        (fyf * cos(steering) + fyr) / p.mass -
        r * vx;

    MX dr =
        (p.frontAxleDistance * fyf * cos(steering) -
         p.rearAxleDistance * fyr) / p.yawInertia;

    return casadi::MX::vertcat(
        std::vector<MX>{dx, dy, r, dvx, dvy, dr}
    );
}

MX integrateRK2(
    MX state,
    const MX& steering,
    const MX& acceleration,
    double dt,
    const DynamicBicycleParameters& p
) {
    // Match the standalone model's maximum
    // 5 ms internal integration interval.
    // Optimizer-only integration interval.
    // Standalone C++ vehicle model retains its 5 ms integration.
    constexpr double optimizerIntegrationStep = 0.005;

    const int substeps =
        std::max(1, static_cast<int>(
            std::ceil(dt / optimizerIntegrationStep)
        ));

    const double h = dt / substeps;

    for (int i = 0; i < substeps; ++i) {
        MX k1 = derivative(state, steering, acceleration, p);
        MX midpoint = state + 0.5 * h * k1;
        MX k2 = derivative(midpoint, steering, acceleration, p);

        state = state + h * k2;
    }

    return state;
}

} // namespace

DynamicMPCOptimizer::DynamicMPCOptimizer(
    const MPCConfig& config,
    const DynamicBicycleParameters& parameters
)
    : config_(config),
      parameters_(parameters) {

    if (config_.horizon <= 0 ||
        config_.dt <= 0.0 ||
        config_.maxSpeed <= 0.5 ||
        config_.maxSteering <= 0.0 ||
        config_.maxSteeringRate <= 0.0 ||
        config_.minAcceleration > config_.maxAcceleration ||
        parameters_.mass <= 0.0 ||
        parameters_.yawInertia <= 0.0 ||
        parameters_.frontAxleDistance <= 0.0 ||
        parameters_.rearAxleDistance <= 0.0 ||
        parameters_.frontCorneringStiffness <= 0.0 ||
        parameters_.rearCorneringStiffness <= 0.0) {
        throw std::invalid_argument(
            "Invalid Dynamic MPC configuration or vehicle parameters"
        );
    }

    using namespace casadi;

    const int N = config_.horizon;
    const int stateCount = NX * (N + 1);
    const int decisionCount = stateCount + NU * N;

    // Decision variables:
    // [X0 ... XN, U0 ... U(N-1)]
    MX Z = MX::sym("Z", decisionCount);

    // Parameters:
    // 6 initial state values
    // 4*N reference values
    // previous steering, physical steering, steering rate
    MX P = MX::sym("P", 6 + 4 * N + 3);

    auto stateAt = [&](int k) {
        std::vector<MX> elements;
        for (int j = 0; j < NX; ++j)
            elements.push_back(Z(NX * k + j));
        return casadi::MX::vertcat(elements);
    };

    auto controlAt = [&](int k, int j) {
        return Z(stateCount + NU * k + j);
    };

    MX totalCost = MX(0.0);
    std::vector<MX> constraints;

    // Initial-state equality.
    MX initial = stateAt(0);
    for (int j = 0; j < NX; ++j)
        constraints.push_back(initial(j) - P(j));

    MX previousSteering = P(6 + 4 * N);
    MX physicalSteering = P(7 + 4 * N);
    MX physicalSteeringRate = P(8 + 4 * N);

    const SteeringSecondOrder actuator(
        config_.steeringNaturalFrequency,
        config_.steeringDampingRatio,
        config_.dt
    );

    for (int k = 0; k < N; ++k) {
        MX current = stateAt(k);
        MX next = stateAt(k + 1);

        MX steering = controlAt(k, 0);
        MX acceleration = controlAt(k, 1);

        MX steeringChange = steering - previousSteering;

        MX previousChange = (k == 0)
            ? MX(0.0)
            : previousSteering -
                ((k == 1)
                    ? P(6 + 4 * N)
                    : controlAt(k - 2, 0));

        MX effectiveSteering = steering;

        if (config_.enableSteeringDynamics) {
            MX nextAngle;
            MX nextRate;

            actuator.step(
                physicalSteering,
                physicalSteeringRate,
                steering,
                nextAngle,
                nextRate
            );

            effectiveSteering = actuator.meanAngle(
                physicalSteering,
                physicalSteeringRate,
                nextAngle,
                nextRate,
                steering
            );

            physicalSteering = nextAngle;
            physicalSteeringRate = nextRate;
        }

        MX predicted = integrateRK2(
            current,
            effectiveSteering,
            acceleration,
            config_.dt,
            parameters_
        );

        // Multiple-shooting dynamics equality constraints.
        for (int j = 0; j < NX; ++j)
            constraints.push_back(next(j) - predicted(j));

        const int offset = 6 + 4 * k;

        MX dx = next(0) - P(offset);
        MX dy = next(1) - P(offset + 1);

        MX headingDifference = next(2) - P(offset + 2);

        MX headingError = atan2(
            sin(headingDifference),
            cos(headingDifference)
        );

        MX speedError = next(3) - P(offset + 3);

        totalCost +=
            config_.positionWeight * (pow(dx, 2) + pow(dy, 2)) +
            config_.headingWeight * pow(headingError, 2) +
            config_.speedWeight * pow(speedError, 2) +
            config_.steeringWeight * pow(steering, 2) +
            config_.accelerationWeight * pow(acceleration, 2) +
            config_.steeringSmoothnessWeight *
                pow(steeringChange, 2) +
            config_.steeringSecondDifferenceWeight *
                pow(steeringChange - previousChange, 2);

        // Steering-command rate constraint.
        constraints.push_back(steeringChange);

        previousSteering = steering;
    }

    MXDict problem;
    problem["x"] = Z;
    problem["p"] = P;
    problem["f"] = totalCost;
    problem["g"] = casadi::MX::vertcat(constraints);

    Dict options;
    options["ipopt.print_level"] = 0;
    options["ipopt.max_iter"] = 300;
    options["print_time"] = false;
    options["record_time"] = true;

    // Phase 3.2: computational graph optimization.
    // Preserve the exact NLP and vehicle dynamics.
    options["expand"] = true;

    solver_ = nlpsol(
        "f1_dynamic_mpc",
        "ipopt",
        problem,
        options
    );
}

DynamicMPCResult DynamicMPCOptimizer::solve(
    const DynamicBicycleState& initialState,
    const std::vector<MPCReference>& references,
    double previousSteering,
    double measuredSteering,
    double measuredSteeringRate
) {
    DynamicMPCResult result;

    const int N = config_.horizon;

    if (!finiteState(initialState) ||
        initialState.vx < 0.5 ||
        initialState.vx > config_.maxSpeed ||
        references.size() != static_cast<size_t>(N) ||
        !std::isfinite(previousSteering)) {
        std::cerr << "Invalid Dynamic MPC input\n";
        return result;
    }

    for (const auto& ref : references) {
        if (!std::isfinite(ref.x) ||
            !std::isfinite(ref.y) ||
            !std::isfinite(ref.heading) ||
            !std::isfinite(ref.speed)) {
            std::cerr << "Invalid Dynamic MPC reference\n";
            return result;
        }
    }

    if (!std::isfinite(measuredSteering))
        measuredSteering = previousSteering;

    if (!std::isfinite(measuredSteeringRate))
        measuredSteeringRate = 0.0;

    try {
        const int stateCount = NX * (N + 1);
        const int decisionCount = stateCount + NU * N;

        std::vector<double> parameters = {
            initialState.x,
            initialState.y,
            initialState.heading,
            initialState.vx,
            initialState.vy,
            initialState.yawRate
        };

        for (const auto& ref : references) {
            parameters.push_back(ref.x);
            parameters.push_back(ref.y);
            parameters.push_back(ref.heading);
            parameters.push_back(ref.speed);
        }

        parameters.push_back(previousSteering);
        parameters.push_back(measuredSteering);
        parameters.push_back(measuredSteeringRate);

        std::vector<double> lower(
            decisionCount, -casadi::inf
        );
        std::vector<double> upper(
            decisionCount, casadi::inf
        );
        std::vector<double> guess(decisionCount, 0.0);

        auto putState = [&](int k, const DynamicBicycleState& s) {
            int o = NX * k;
            guess[o] = s.x;
            guess[o + 1] = s.y;
            guess[o + 2] = s.heading;
            guess[o + 3] = s.vx;
            guess[o + 4] = s.vy;
            guess[o + 5] = s.yawRate;
        };

        // Construct a dynamically consistent initial guess
        // by rolling out the calibrated C++ model.
        DynamicBicycleModel model(parameters_);
        DynamicBicycleState state = initialState;

        putState(0, state);

        double physicalAngle = measuredSteering;
        double physicalRate = measuredSteeringRate;

        const SteeringSecondOrder actuator(
            config_.steeringNaturalFrequency,
            config_.steeringDampingRatio,
            config_.dt
        );

        for (int k = 0; k < N; ++k) {
            int controlOffset = stateCount + NU * k;

            double steering = previousSteering;
            double acceleration = 0.0;

            if (previousControls_.size() ==
                static_cast<size_t>(NU * N)) {
                const int source = std::min(k + 1, N - 1);
                steering = previousControls_[NU * source];
                acceleration = previousControls_[NU * source + 1];
            }

            steering = std::clamp(
                steering,
                -config_.maxSteering,
                config_.maxSteering
            );

            acceleration = std::clamp(
                acceleration,
                config_.minAcceleration,
                config_.maxAcceleration
            );

            guess[controlOffset] = steering;
            guess[controlOffset + 1] = acceleration;

            lower[controlOffset] = -config_.maxSteering;
            upper[controlOffset] = config_.maxSteering;

            lower[controlOffset + 1] = config_.minAcceleration;
            upper[controlOffset + 1] = config_.maxAcceleration;

            DynamicBicycleControl control{
                steering, acceleration
            };

            if (config_.enableSteeringDynamics) {
                double nextAngle = 0.0;
                double nextRate = 0.0;

                actuator.step(
                    physicalAngle, physicalRate,
                    steering, nextAngle, nextRate
                );

                control.steering = actuator.meanAngle(
                    physicalAngle, physicalRate,
                    nextAngle, nextRate, steering
                );

                physicalAngle = nextAngle;
                physicalRate = nextRate;
            }

            state = model.predict(
                state, control, config_.dt
            );

            putState(k + 1, state);
        }

        // Forward-speed bounds at every shooting node.
        for (int k = 0; k <= N; ++k) {
            const int index = NX * k + 3;
            lower[index] = 0.5;
            upper[index] = config_.maxSpeed;
        }

        // Constraints:
        // 6 initial equalities
        // 6*N dynamics equalities
        // N steering-rate inequalities
        const int equalityCount = NX * (N + 1);
        const int constraintCount = equalityCount + N;

        std::vector<double> lowerG(constraintCount, 0.0);
        std::vector<double> upperG(constraintCount, 0.0);

        const double maxStep =
            config_.maxSteeringRate * config_.dt;

        // Constraint order is interleaved:
        // initial equality, then 6 dynamics + 1 rate per step.
        for (int k = 0; k < N; ++k) {
            int rateIndex = NX + k * (NX + 1) + NX;

            lowerG[rateIndex] = -maxStep;
            upperG[rateIndex] = maxStep;
        }

        DMDict arguments;
        arguments["x0"] = DM(guess);
        arguments["p"] = DM(parameters);
        arguments["lbx"] = DM(lower);
        arguments["ubx"] = DM(upper);
        arguments["lbg"] = DM(lowerG);
        arguments["ubg"] = DM(upperG);

        DMDict solution = solver_(arguments);

        if (!static_cast<bool>(solver_.stats().at("success"))) {
            std::cerr << "Dynamic MPC solver did not converge\n";
            return result;
        }

        casadi::DM optimized = solution.at("x");

        std::vector<double> newControls;
        newControls.reserve(NU * N);

        result.predictedStates.reserve(N);
        result.predictedControls.reserve(N);

        for (int k = 0; k < N; ++k) {
            int stateOffset = NX * (k + 1);
            int controlOffset = stateCount + NU * k;

            DynamicBicycleState predicted;
            predicted.x = static_cast<double>(optimized(stateOffset));
            predicted.y = static_cast<double>(optimized(stateOffset + 1));
            predicted.heading =
                static_cast<double>(optimized(stateOffset + 2));
            predicted.vx =
                static_cast<double>(optimized(stateOffset + 3));
            predicted.vy =
                static_cast<double>(optimized(stateOffset + 4));
            predicted.yawRate =
                static_cast<double>(optimized(stateOffset + 5));

            DynamicBicycleControl control;
            control.steering =
                static_cast<double>(optimized(controlOffset));
            control.acceleration =
                static_cast<double>(optimized(controlOffset + 1));

            if (!finiteState(predicted) ||
                !std::isfinite(control.steering) ||
                !std::isfinite(control.acceleration)) {
                std::cerr << "Nonfinite Dynamic MPC solution\n";
                return result;
            }

            result.predictedStates.push_back(predicted);
            result.predictedControls.push_back(control);

            newControls.push_back(control.steering);
            newControls.push_back(control.acceleration);
        }

        result.control = result.predictedControls.front();
        result.totalCost =
            static_cast<double>(solution.at("f"));

        previousControls_ = std::move(newControls);
        result.success = true;

    } catch (const std::exception& error) {
        std::cerr << "Dynamic MPC error: "
                  << error.what() << '\n';
    }

    return result;
}
