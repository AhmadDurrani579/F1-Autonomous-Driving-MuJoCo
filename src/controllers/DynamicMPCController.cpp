#include "DynamicMPCController.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <exception>

namespace {

MPCConfig makeDynamicConfig() {
    MPCConfig config;

    config.horizon = 10;
    config.dt = 0.1;
    config.maxSpeed = 45.0;

    // DYNAMIC_MPC_LONGITUDINAL_V1
    config.minAcceleration = -3.0;
    config.maxAcceleration = 3.0;

    config.maxPlannedAcceleration = 3.0;
    config.maxPlannedDeceleration = 3.0;

    // DYNAMIC_MPC_LATERAL_V2
    config.maxLateralAcceleration = 8.0;

    config.enableSteeringDynamics = true;
    config.steeringNaturalFrequency = 52.41;
    config.steeringDampingRatio = 0.988;

    return config;
}

DynamicBicycleParameters makeDynamicParameters() {
    DynamicBicycleParameters parameters;

    parameters.mass = 746.0;
    parameters.yawInertia = 2083.158;

    parameters.frontAxleDistance = 1.804826;
    parameters.rearAxleDistance = 1.795174;

    parameters.frontCorneringStiffness = 389772.37;
    parameters.rearCorneringStiffness = 265073.09;

    return parameters;
}

} // namespace

DynamicMPCController::DynamicMPCController(
    const std::string& waypointFile
)
    : config_(makeDynamicConfig()),
      parameters_(makeDynamicParameters()),
      trackReference_(waypointFile, 0.0),
      optimizer_(config_, parameters_) {

    std::printf(
        "[DYNAMIC MPC] Controller initialized\n"
        "[DYNAMIC MPC] Horizon=%d dt=%.3f\n"
        "[DYNAMIC MPC] Target speed=%.2f m/s\n",
        config_.horizon,
        config_.dt,
        targetSpeed_
    );
}

void DynamicMPCController::reset() {
    optimizer_.resetWarmStart();
    latestControl_ = {0.0, 0.0};
    hasValidControl_ = false;

    lastSolveTime_ =
        -std::numeric_limits<double>::infinity();

    lastSolveMs_ = 0.0;
    totalSolveMs_ = 0.0;
    maxSolveMs_ = 0.0;

    solveCount_ = 0;
    failureCount_ = 0;
    deadlineMisses_ = 0;
}

void DynamicMPCController::setTargetSpeed(double speed) {
    if (!std::isfinite(speed)) {
        return;
    }

    targetSpeed_ = std::clamp(
        speed,
        0.0,
        config_.maxSpeed
    );

    hasValidControl_ = false;

    lastSolveTime_ =
        -std::numeric_limits<double>::infinity();
}

void DynamicMPCController::update(
    const DynamicBicycleState& state,
    double simulationTime,
    double previousSteering,
    double measuredSteering,
    double measuredSteeringRate
) {
    if (!std::isfinite(simulationTime) ||
        !std::isfinite(state.x) ||
        !std::isfinite(state.y) ||
        !std::isfinite(state.heading) ||
        !std::isfinite(state.vx) ||
        !std::isfinite(state.vy) ||
        !std::isfinite(state.yawRate) ||
        !std::isfinite(previousSteering) ||
        !std::isfinite(measuredSteering) ||
        !std::isfinite(measuredSteeringRate)) {

        hasValidControl_ = false;
        latestControl_ = {0.0, 0.0};
        return;
    }

    if (simulationTime < lastSolveTime_) {
        reset();
    }

    // Do not falsify the measured speed to satisfy
    // the optimizer's initial-state constraints.
    if (state.vx < 0.5 ||
        state.vx > config_.maxSpeed ||
        targetSpeed_ < 0.5) {

        hasValidControl_ = false;
        latestControl_ = {0.0, 0.0};

        lastSolveTime_ =
            -std::numeric_limits<double>::infinity();

        return;
    }

    // Run the optimizer at 10 Hz.
    if (simulationTime - lastSolveTime_
        < config_.dt - 1e-9) {
        return;
    }

    lastSolveTime_ = simulationTime;

    const auto start =
        std::chrono::steady_clock::now();

    bool success = false;

    try {
        // Reference generation uses the same
        // chassis-centred position as the dynamic state.
        BicycleState referenceState;

        referenceState.x = state.x;
        referenceState.y = state.y;
        referenceState.heading = state.heading;
        referenceState.speed = state.vx;

        const auto references =
            trackReference_.generate(
                referenceState,
                config_,
                targetSpeed_
            );

        const auto result = optimizer_.solve(
            state,
            references,
            previousSteering,
            measuredSteering,
            measuredSteeringRate
        );

        success =
            result.success &&
            std::isfinite(result.control.steering) &&
            std::isfinite(result.control.acceleration);

        if (success) {
            latestControl_ = result.control;
        }

    } catch (const std::exception& error) {
        std::fprintf(
            stderr,
            "[DYNAMIC MPC] Error: %s\n",
            error.what()
        );
    }

    const auto finish =
        std::chrono::steady_clock::now();

    lastSolveMs_ =
        std::chrono::duration<double, std::milli>(
            finish - start
        ).count();

    ++solveCount_;

    totalSolveMs_ += lastSolveMs_;

    maxSolveMs_ = std::max(
        maxSolveMs_,
        lastSolveMs_
    );

    if (lastSolveMs_ > config_.dt * 1000.0) {
        ++deadlineMisses_;
    }

    hasValidControl_ = success;

    if (!success) {
        ++failureCount_;
        latestControl_ = {0.0, 0.0};
    }

    std::printf(
        "[DYNAMIC MPC] t=%.3f "
        "vx=%.3f vy=%.3f yaw_rate=%.5f "
        "steering=%.5f acceleration=%.3f "
        "update_ms=%.3f average_ms=%.3f "
        "maximum_ms=%.3f valid=%d "
        "failures=%zu deadline_misses=%zu\n",
        simulationTime,
        state.vx,
        state.vy,
        state.yawRate,
        latestControl_.steering,
        latestControl_.acceleration,
        lastSolveMs_,
        averageSolveMs(),
        maxSolveMs_,
        hasValidControl_ ? 1 : 0,
        failureCount_,
        deadlineMisses_
    );
}

double DynamicMPCController::computeSteering(
    const VehicleState& state
) {
    (void)state;

    return hasValidControl_
        ? latestControl_.steering
        : 0.0;
}

double DynamicMPCController::computeTargetSpeed(
    const VehicleState& state,
    double maximumSpeed
) const {
    (void)state;

    return std::min(
        targetSpeed_,
        std::max(0.0, maximumSpeed)
    );
}

double DynamicMPCController::crossTrackError(
    const VehicleState& state
) const {
    try {
        BicycleState referenceState;

        referenceState.x = state.x;
        referenceState.y = state.y;
        referenceState.heading = state.heading;
        referenceState.speed = state.speed;

        MPCConfig referenceConfig = config_;

        referenceConfig.horizon = 1;
        referenceConfig.enableCurvatureSpeedPlanner = false;

        const auto references =
            trackReference_.generate(
                referenceState,
                referenceConfig,
                0.0
            );

        if (references.empty()) {
            return std::numeric_limits<double>::quiet_NaN();
        }

        return std::hypot(
            state.x - references.front().x,
            state.y - references.front().y
        );

    } catch (const std::exception&) {
        return std::numeric_limits<double>::quiet_NaN();
    }
}
