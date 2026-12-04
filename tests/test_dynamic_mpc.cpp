#include "../src/controllers/DynamicMPCOptimizer.h"

#include <cmath>
#include <iostream>
#include <vector>

int main() {
    MPCConfig config;
    config.horizon = 20;
    config.dt = 0.1;
    config.maxSpeed = 30.0;

    DynamicBicycleParameters parameters;
    parameters.mass = 746.0;
    parameters.yawInertia = 2083.158;
    parameters.frontAxleDistance = 1.804826;
    parameters.rearAxleDistance = 1.795174;
    parameters.frontCorneringStiffness = 389772.37;
    parameters.rearCorneringStiffness = 265073.09;

    DynamicMPCOptimizer optimizer(config, parameters);

    DynamicBicycleState initial;
    initial.x = 0.0;
    initial.y = 0.0;
    initial.heading = 0.0;
    initial.vx = 8.0;
    initial.vy = 0.0;
    initial.yawRate = 0.0;

    std::vector<MPCReference> references;

    for (int k = 0; k < config.horizon; ++k) {
        MPCReference ref;
        ref.x = 8.0 * config.dt * (k + 1);
        ref.y = 0.0;
        ref.heading = 0.0;
        ref.speed = 8.0;
        references.push_back(ref);
    }

    auto result = optimizer.solve(
        initial, references, 0.0, 0.0, 0.0
    );

    if (!result.success) {
        std::cerr << "DYNAMIC_MPC_SOLVER_FAILED\n";
        return 1;
    }

    if (result.predictedStates.size() !=
        static_cast<size_t>(config.horizon)) {
        std::cerr << "INVALID_PREDICTION_HORIZON\n";
        return 1;
    }

    const auto& finalState = result.predictedStates.back();

    std::cout << "\nDYNAMIC MPC VALIDATION\n";
    std::cout << "========================\n";
    std::cout << "Solver: SUCCESS\n";
    std::cout << "Steering: "
              << result.control.steering << " rad\n";
    std::cout << "Acceleration: "
              << result.control.acceleration << " m/s2\n";
    std::cout << "Final X: " << finalState.x << " m\n";
    std::cout << "Final Y: " << finalState.y << " m\n";
    std::cout << "Final speed: " << finalState.vx << " m/s\n";
    std::cout << "Total cost: " << result.totalCost << '\n';

    if (std::abs(finalState.x - 16.0) > 0.2 ||
        std::abs(finalState.y) > 0.1 ||
        std::abs(finalState.vx - 8.0) > 0.2 ||
        std::abs(result.control.steering) > 0.05) {
        std::cerr << "DYNAMIC_MPC_TRAJECTORY_CHECK_FAILED\n";
        return 1;
    }

    std::cout << "DYNAMIC_MPC_STANDALONE_TEST_PASSED\n";
    return 0;
}
