#include "MPCOptimizer.h"
#include "MPCConstraints.h"
#include "SteeringSecondOrder.h"

#include <casadi/casadi.hpp>

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

MPCOptimizer::MPCOptimizer(const MPCConfig& config)
    : config_(config) {

    if (config_.horizon <= 0 ||
        config_.dt <= 0.0 ||
        config_.wheelbase <= 0.0 ||
        config_.maxSteering <= 0.0 ||
        config_.maxSpeed <= 0.0 ||
        config_.minAcceleration > config_.maxAcceleration) {
        throw std::invalid_argument(
            "Invalid MPC configuration"
        );
    }

    using namespace casadi;

    const int N = config_.horizon;

    // Two controls per prediction step:
    // steering, acceleration.
    MX U = MX::sym("U", 2 * N);

    // Parameters:
    // 4 initial state values + 4 values per reference.
    MX P = MX::sym("P", 7 + 4 * N);

    MX x = P(0);
    MX y = P(1);
    MX psi = P(2);
    MX v = P(3);

    MX physicalSteering = P(5 + 4 * N);
    MX physicalSteeringRate = P(6 + 4 * N);
    const SteeringSecondOrder dynamics(
        config_.steeringNaturalFrequency,
        config_.steeringDampingRatio,
        config_.dt);


    MX totalCost = 0;

    std::vector<MX> speedConstraints;
    speedConstraints.reserve(N);

    std::vector<MX> steeringRateConstraints;
    steeringRateConstraints.reserve(N);

    for (int k = 0; k < N; ++k) {
        MX steering = U(2 * k);
        MX acceleration = U(2 * k + 1);

        MX priorSteering = (k == 0)
            ? P(4 + 4 * N)
            : U(2 * (k - 1));

        MX steeringChange = steering - priorSteering;

        MX previousSteeringChange =
            (k == 0)
                ? MX(0.0)
                : priorSteering -
                    ((k == 1)
                        ? P(4 + 4 * N)
                        : U(2 * (k - 2)));

        MX steeringSecondDifference = steeringChange - previousSteeringChange;

        MX yawSteering = steering;
        MX nextPhysicalSteering = physicalSteering;
        MX nextPhysicalSteeringRate = physicalSteeringRate;
        if (config_.enableSteeringDynamics) {
            // Exact zero-order-hold actuator propagation at the MPC interval.
            dynamics.step(physicalSteering, physicalSteeringRate, steering,
                          nextPhysicalSteering, nextPhysicalSteeringRate);
            // Mean angle over the prediction interval, avoiding large errors
            // from treating a fast actuator as fixed for the entire 0.1 s.
            yawSteering = dynamics.meanAngle(
                physicalSteering, physicalSteeringRate,
                nextPhysicalSteering, nextPhysicalSteeringRate, steering);
        }

        // Midpoint integration (RK2) for bicycle kinematics.
        MX deltaPsi =
            (v / config_.wheelbase) *
            tan(yawSteering) * config_.dt;

        MX midpointPsi = psi + 0.5 * deltaPsi;

        MX nextX =
            x + v * cos(midpointPsi) * config_.dt;

        MX nextY =
            y + v * sin(midpointPsi) * config_.dt;

        MX nextPsi = psi + deltaPsi;

        MX nextV =
            v + acceleration * config_.dt;

        x = nextX;
        y = nextY;
        psi = nextPsi;
        v = nextV;

        if (config_.enableSteeringDynamics) {
            physicalSteering = nextPhysicalSteering;
            physicalSteeringRate = nextPhysicalSteeringRate;
        }

        // Four reference values for this step.
        const int offset = 4 + 4 * k;

        MX referenceX = P(offset);
        MX referenceY = P(offset + 1);
        MX referenceHeading = P(offset + 2);
        MX referenceSpeed = P(offset + 3);

        MX dx = x - referenceX;
        MX dy = y - referenceY;

        MX headingDifference =
            psi - referenceHeading;

        MX headingError = atan2(
            sin(headingDifference),
            cos(headingDifference)
        );

        MX speedError = v - referenceSpeed;

        // Same weights as our MPCCost implementation.
        totalCost +=
            config_.positionWeight *
                (pow(dx, 2) + pow(dy, 2)) +
            config_.headingWeight *
                pow(headingError, 2) +
            config_.speedWeight *
                pow(speedError, 2) +
            config_.steeringWeight *
                pow(steering, 2) +
            config_.accelerationWeight *
                pow(acceleration, 2) +
              config_.steeringSmoothnessWeight *
                  pow(steeringChange, 2) + 
              config_.steeringSecondDifferenceWeight *
                  pow(steeringSecondDifference, 2);

        speedConstraints.push_back(v);
        steeringRateConstraints.push_back(steeringChange);
    }

    MXDict problem;

    problem["x"] = U;
    problem["p"] = P;
    problem["f"] = totalCost;
    // Speed constraints followed by steering-rate constraints.
    std::vector<MX> allConstraints = speedConstraints;
    allConstraints.insert(
        allConstraints.end(),
        steeringRateConstraints.begin(),
        steeringRateConstraints.end()
    );

    problem["g"] = vertcat(allConstraints);

    Dict options;
    options["ipopt.print_level"] = 0;
    options["ipopt.max_iter"] = 200;
    options["print_time"] = false;

    // Create the solver ONCE.
    solver_ = nlpsol(
        "f1_mpc",
        "ipopt",
        problem,
        options
    );
}

MPCResult MPCOptimizer::solve(
    const BicycleState& initialState,
    const std::vector<MPCReference>& references,
    double previousSteering,
    double measuredSteering,
    double measuredSteeringRate
) {
    MPCResult result;

    const int N = config_.horizon;

    if (!std::isfinite(measuredSteering)) {
        measuredSteering = previousSteering;
    }
    if (!std::isfinite(measuredSteeringRate)) {
        measuredSteeringRate = 0.0;
    }

    if (!std::isfinite(previousSteering)) {
        std::cerr << "Invalid previous steering\n";
        return result;
    }

    if (references.size() != static_cast<size_t>(N)) {
        std::cerr << "MPC requires exactly "
                  << N << " reference points\n";
        return result;
    }

    MPCConstraints constraints(config_);

    if (!constraints.isFeasible(
            initialState,
            BicycleControl{0.0, 0.0})) {
        std::cerr << "Invalid initial MPC state\n";
        return result;
    }

    for (const auto& ref : references) {
        if (!std::isfinite(ref.x) ||
            !std::isfinite(ref.y) ||
            !std::isfinite(ref.heading) ||
            !std::isfinite(ref.speed)) {
            std::cerr << "Invalid MPC reference\n";
            return result;
        }
    }

    try {
        using namespace casadi;

        // Current vehicle state + reference trajectory.
        std::vector<double> parameters;
        parameters.reserve(7 + 4 * N);

        parameters.push_back(initialState.x);
        parameters.push_back(initialState.y);
        parameters.push_back(initialState.heading);
        parameters.push_back(initialState.speed);

        for (const auto& ref : references) {
            parameters.push_back(ref.x);
            parameters.push_back(ref.y);
            parameters.push_back(ref.heading);
            parameters.push_back(ref.speed);
        }

        // Previous applied steering for smoothness cost.
        parameters.push_back(previousSteering);
        parameters.push_back(measuredSteering);
        parameters.push_back(measuredSteeringRate);

        // Bounds on steering and acceleration.
        std::vector<double> lowerControls(2 * N);
        std::vector<double> upperControls(2 * N);
        std::vector<double> initialGuess(2 * N, 0.0);

        for (int k = 0; k < N; ++k) {
            lowerControls[2 * k] =
                -config_.maxSteering;

            upperControls[2 * k] =
                config_.maxSteering;

            lowerControls[2 * k + 1] =
                config_.minAcceleration;

            upperControls[2 * k + 1] =
                config_.maxAcceleration;
        }

        // Shift the previous solution forward one step.
        // This gives IPOPT a useful initial guess.
        if (previousControls_.size() ==
            static_cast<size_t>(2 * N)) {

            for (int k = 0; k < N; ++k) {
                int sourceStep = (k + 1 < N) ? k + 1 : N - 1;

                initialGuess[2 * k] =
                    previousControls_[2 * sourceStep];

                initialGuess[2 * k + 1] =
                    previousControls_[2 * sourceStep + 1];
            }
        }

        DMDict arguments;

        arguments["x0"] = DM(initialGuess);
        arguments["p"] = DM(parameters);

        arguments["lbx"] = DM(lowerControls);
        arguments["ubx"] = DM(upperControls);

        // Enforce maximum steering change at every MPC step.
        const double maxSteeringStep =
            config_.maxSteeringRate * config_.dt;

        std::vector<double> lowerConstraints(2 * N, 0.0);
        std::vector<double> upperConstraints(
            2 * N, config_.maxSpeed
        );

        for (int k = 0; k < N; ++k) {
            lowerConstraints[N + k] = -maxSteeringStep;
            upperConstraints[N + k] = maxSteeringStep;
        }

        arguments["lbg"] = DM(lowerConstraints);
        arguments["ubg"] = DM(upperConstraints);

        // Reuse the solver created in the constructor.
        DMDict solution = solver_(arguments);

        auto stats = solver_.stats();

        if (!static_cast<bool>(stats.at("success"))) {
            std::cerr << "MPC solver did not converge\n";
            return result;
        }

        DM optimizedControls = solution.at("x");

        KinematicBicycleModel model(config_.wheelbase);

        BicycleState state = initialState;

        double predictedSteering = measuredSteering;
        double predictedSteeringRate = measuredSteeringRate;
        // Same exact-discrete model as the CasADi optimisation objective.
        const SteeringSecondOrder dynamics(
            config_.steeringNaturalFrequency,
            config_.steeringDampingRatio,
            config_.dt);

        result.predictedStates.reserve(N);
        result.predictedControls.reserve(N);

        std::vector<double> newControls;
        newControls.reserve(2 * N);

        for (int k = 0; k < N; ++k) {
            BicycleControl control{
                static_cast<double>(
                    optimizedControls(2 * k)),
                static_cast<double>(
                    optimizedControls(2 * k + 1))
            };

            newControls.push_back(control.steering);
            newControls.push_back(control.acceleration);

            result.predictedControls.push_back(control);

            BicycleControl physicalControl = control;

            if (config_.enableSteeringDynamics) {
                double nextAngle = 0.0;
                double nextRate = 0.0;
                dynamics.step(predictedSteering, predictedSteeringRate,
                              control.steering, nextAngle, nextRate);
                physicalControl.steering = dynamics.meanAngle(
                    predictedSteering, predictedSteeringRate,
                    nextAngle, nextRate, control.steering);
                predictedSteering = nextAngle;
                predictedSteeringRate = nextRate;
            }

            state = model.predict(
                state,
                physicalControl,
                config_.dt
            );

            result.predictedStates.push_back(state);

            if (k == 0) {
                result.control = control;
            }
        }

        result.totalCost =
            static_cast<double>(solution.at("f"));

        result.success = true;

        // Only store a new warm start after success.
        previousControls_ = std::move(newControls);

        return result;

    } catch (const std::exception& error) {
        std::cerr << "MPC optimisation error: "
                  << error.what() << '\n';
        return result;
    }
}
