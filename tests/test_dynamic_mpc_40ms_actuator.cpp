#include "../src/controllers/SteeringSecondOrder.h"
#include "../src/controllers/DynamicMPCOptimizer.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <vector>

namespace {

constexpr double PI = 3.14159265358979323846;

double wrapAngle(double angle) {
    return std::atan2(std::sin(angle), std::cos(angle));
}

double distance(double x1, double y1, double x2, double y2) {
    return std::hypot(x1 - x2, y1 - y2);
}

} // namespace

int main() {
    MPCConfig config;
    config.maxSpeed = 45.0; // 40 m/s benchmark only
    config.horizon = 10;
    config.dt = 0.1;
    config.maxSpeed = 45.0;

    DynamicBicycleParameters parameters;
    parameters.mass = 746.0;
    parameters.yawInertia = 2083.158;
    parameters.frontAxleDistance = 1.804826;
    parameters.rearAxleDistance = 1.795174;
    parameters.frontCorneringStiffness = 389772.37;
    parameters.rearCorneringStiffness = 265073.09;

    DynamicMPCOptimizer optimizer(config, parameters);
    DynamicBicycleModel vehicle(parameters);

    SteeringSecondOrder actuator(
        config.steeringNaturalFrequency,
        config.steeringDampingRatio,
        config.dt
    );

    double physicalSteering = 0.0;
    double physicalSteeringRate = 0.0;

    // Circular reference: 50 m radius, 8 m/s.
    constexpr double radius = 300.0;
    constexpr double targetSpeed = 40.0;
    constexpr int simulationSteps = 30;

    const double angularSpeed = targetSpeed / radius;

    DynamicBicycleState state;
    state.x = 0.0;
    state.y = 0.0;
    state.heading = 0.0;
    state.vx = targetSpeed;
    state.vy = 0.0;
    state.yawRate = 0.0;

    double previousSteering = 0.0;
    double maxPositionError = 0.0;
    double sumSquaredError = 0.0;
    double maxSolveMs = 0.0;
    double sumSolveMs = 0.0;
    double maxSteering = 0.0;
    double maxLateralSpeed = 0.0;
    double maxYawRate = 0.0;
    int successfulSteps = 0;

    // Start on a circular path tangent to the X axis.
    // Circle centre: (0, radius).
    auto referenceAt = [&](double time) {
        const double theta = angularSpeed * time;

        MPCReference ref;
        ref.x = radius * std::sin(theta);
        ref.y = radius * (1.0 - std::cos(theta));
        ref.heading = theta;
        ref.speed = targetSpeed;
        return ref;
    };

    std::cout << std::fixed << std::setprecision(4);
    std::cout << "DYNAMIC MPC 40 M/S CORNERING VALIDATION\n";
    std::cout << "Radius: " << radius << " m\n";
    std::cout << "Target speed: " << targetSpeed << " m/s\n";
    std::cout << "Steps: " << simulationSteps << "\n\n";

    std::cout << "Step  Error(m)  Steering(rad)  "
                 "Vy(m/s)  Yaw(rad/s)  Solve(ms)\n";

    for (int step = 0; step < simulationSteps; ++step) {
        const double time = step * config.dt;

        std::vector<MPCReference> references;
        references.reserve(config.horizon);

        for (int k = 0; k < config.horizon; ++k) {
            references.push_back(
                referenceAt(time + (k + 1) * config.dt)
            );
        }

        const auto start = std::chrono::steady_clock::now();

        auto result = optimizer.solve(
            state,
            references,
            previousSteering,
            physicalSteering,
            physicalSteeringRate
        );

        const auto finish = std::chrono::steady_clock::now();

        const double solveMs =
            std::chrono::duration<double, std::milli>(
                finish - start
            ).count();

        if (!result.success) {
            std::cerr << "DYNAMIC_MPC_CORNERING_SOLVER_FAILED"
                      << " at step " << step << '\n';
            return 1;
        }

        const DynamicBicycleControl control = result.control;

        // Apply the optimized command to the standalone
        // dynamic bicycle model for one control interval.
        double nextPhysicalSteering = 0.0;
        double nextPhysicalSteeringRate = 0.0;

        actuator.step(
            physicalSteering,
            physicalSteeringRate,
            control.steering,
            nextPhysicalSteering,
            nextPhysicalSteeringRate
        );

        const double meanSteering = actuator.meanAngle(
            physicalSteering,
            physicalSteeringRate,
            nextPhysicalSteering,
            nextPhysicalSteeringRate,
            control.steering
        );

        DynamicBicycleControl appliedControl = control;
        appliedControl.steering = meanSteering;

        state = vehicle.predict(
            state,
            appliedControl,
            config.dt
        );

        physicalSteering = nextPhysicalSteering;
        physicalSteeringRate = nextPhysicalSteeringRate;

        const MPCReference expected =
            referenceAt(time + config.dt);

        const double positionError = distance(
            state.x, state.y, expected.x, expected.y
        );

        maxPositionError =
            std::max(maxPositionError, positionError);

        sumSquaredError += positionError * positionError;
        maxSolveMs = std::max(maxSolveMs, solveMs);
        sumSolveMs += solveMs;

        maxSteering = std::max(
            maxSteering, std::abs(control.steering)
        );

        maxLateralSpeed = std::max(
            maxLateralSpeed, std::abs(state.vy)
        );

        maxYawRate = std::max(
            maxYawRate, std::abs(state.yawRate)
        );

        ++successfulSteps;

        std::cout
            << std::setw(4) << step
            << std::setw(10) << positionError
            << std::setw(15) << control.steering
            << std::setw(10) << state.vy
            << std::setw(12) << state.yawRate
            << std::setw(12) << solveMs
            << '\n';

        previousSteering = control.steering;
    }

    const double rmse =
        std::sqrt(sumSquaredError / successfulSteps);

    const double averageSolveMs =
        sumSolveMs / successfulSteps;

    const MPCReference finalReference =
        referenceAt(simulationSteps * config.dt);

    const double finalHeadingError = std::abs(
        wrapAngle(state.heading - finalReference.heading)
    );

    std::cout << "\n========== SUMMARY ==========\n";
    std::cout << "Successful steps: "
              << successfulSteps << '\n';
    std::cout << "Position RMSE: "
              << rmse << " m\n";
    std::cout << "Max position error: "
              << maxPositionError << " m\n";
    std::cout << "Final heading error: "
              << finalHeadingError << " rad\n";
    std::cout << "Max steering: "
              << maxSteering << " rad\n";
    std::cout << "Max lateral speed: "
              << maxLateralSpeed << " m/s\n";
    std::cout << "Max yaw rate: "
              << maxYawRate << " rad/s\n";
    std::cout << "Average solve time: "
              << averageSolveMs << " ms\n";
    std::cout << "Maximum solve time: "
              << maxSolveMs << " ms\n";

    // Preliminary checks only.
    // These are not high-speed safety acceptance criteria.
    const bool trackingAcceptable =
        rmse < 2.0 &&
        maxPositionError < 4.0 &&
        finalHeadingError < 0.3;

    const bool steeringAcceptable =
        maxSteering <= config.maxSteering + 1e-4;

    if (!trackingAcceptable || !steeringAcceptable) {
        std::cerr
            << "DYNAMIC_MPC_CORNERING_CHECK_FAILED\n";
        return 1;
    }

    std::cout << "DYNAMIC_MPC_40MS_ACTUATOR_TEST_PASSED\n";
    return 0;
}
