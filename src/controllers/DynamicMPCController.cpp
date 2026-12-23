#include "DynamicMPCController.h"
#include "../planning/LocalAvoidancePathUtils.h"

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

    // DYNAMIC_MPC_LATERAL_V3
    //
    // Permit the requested maximum speed on straights, while
    // limiting curved sections using the measured stable envelope.
    config.enableCurvatureSpeedPlanner = true;
    config.maxLateralAcceleration = 6.5;

    // DYNAMIC_MPC_STEERING_SMOOTHNESS_V1
    config.steeringSecondDifferenceWeight = 50.0;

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

    previousAvoidanceMode_ = false;

    prediction_ = MPCPredictionSnapshot{};

    predictionSequence_ = 0;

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

    invalidatePrediction();


    hasValidControl_ = false;

    lastSolveTime_ =
        -std::numeric_limits<double>::infinity();
}

void DynamicMPCController::update(
    const DynamicBicycleState& state,
    double simulationTime,
    double previousSteering,
    double measuredSteering,
    double measuredSteeringRate,
    const f1::LocalAvoidanceTrajectory* avoidance,
    double cruiseSpeedLimit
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

        invalidatePrediction();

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

        invalidatePrediction();

        hasValidControl_ = false;
        latestControl_ = {0.0, 0.0};

        lastSolveTime_ =
            -std::numeric_limits<double>::infinity();

        return;
    }

    const double effectiveTarget=std::min(targetSpeed_,cruiseSpeedLimit);
    if(!std::isfinite(effectiveTarget)||effectiveTarget<0.5){
        invalidatePrediction();hasValidControl_=false;latestControl_={0,0};return;
    }
    const bool avoidanceMode = avoidance != nullptr;

    if (avoidanceMode != previousAvoidanceMode_) {

        optimizer_.resetWarmStart();

        lastSolveTime_ =
            -std::numeric_limits<double>::infinity();

        invalidatePrediction();

        hasValidControl_ = false;

        previousAvoidanceMode_ = avoidanceMode;
    }

    // Run the optimizer at 10 Hz.
    if (simulationTime - lastSolveTime_
        < config_.dt - 1e-9) {
        return;
    }

    lastSolveTime_ = simulationTime;

    invalidatePrediction();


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

        std::vector<MPCReference> references;

        if (avoidance) {

            const auto projection =
                f1::projectAvoidancePath(
                    *avoidance, state.x, state.y
                );

            if (!projection.valid) {
                hasValidControl_ = false;
                return;
            }

            double progress = projection.progress;

            const double speedLimit =
                std::min(effectiveTarget, avoidance->targetSpeed);

            double speed = std::max(0.0, state.vx);

            references.reserve(config_.horizon);

            for (int k = 0; k < config_.horizon; ++k) {

                const double nextSpeed = std::clamp(
                    speedLimit,

                    std::max(
                        0.0,
                        speed -
                        config_.maxPlannedDeceleration * config_.dt
                    ),

                    speed +
                    config_.maxPlannedAcceleration * config_.dt
                );

                progress +=
                    0.5 * (speed + nextSpeed) * config_.dt;

                speed = nextSpeed;

                const auto point =
                    f1::sampleAvoidancePath(
                        *avoidance, progress
                    );

                references.push_back({
                    point.x,
                    point.y,
                    point.heading,
                    speed
                });
            }

        } else {

            references =
                trackReference_.generate(
                    referenceState,
                    config_,
                    effectiveTarget
                );
        }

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

            // F1_MPC_PREDICTION_CAPTURE

            capturePrediction(

                state,

                result,

                references,

                simulationTime
            );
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

    if (prediction_.valid) {

        const auto& first =
            prediction_.states[0];

        const auto& last =
            prediction_.states[
                prediction_.stateCount - 1
            ];

        std::printf(

            "[F1 MPC PREDICTION] "

            "t=%.3f seq=%llu "

            "states=%zu references=%zu controls=%zu "

            "dt=%.3f horizon=%.3fs "

            "distance=%.3fm "

            "start=(%.3f,%.3f) "

            "end=(%.3f,%.3f) "

            "start_heading=%.5f "

            "end_heading=%.5f "

            "start_vx=%.3f end_vx=%.3f "

            "valid=1\n",

            prediction_.timestamp,

            static_cast<unsigned long long>(
                prediction_.sequence
            ),

            prediction_.stateCount,

            prediction_.referenceCount,

            prediction_.controlCount,

            prediction_.dt,

            prediction_.duration(),

            prediction_.pathLength(),

            first.x,
            first.y,

            last.x,
            last.y,

            first.heading,
            last.heading,

            first.vx,
            last.vx
        );
    }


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


void DynamicMPCController::capturePrediction(

    const DynamicBicycleState& state,

    const DynamicMPCResult& result,

    const std::vector<MPCReference>& references,

    double simulationTime

) noexcept
{
    prediction_.valid = false;

    const std::size_t horizon =
        result.predictedStates.size();

    if (!result.success ||

        !std::isfinite(simulationTime) ||

        !std::isfinite(config_.dt) ||

        config_.dt <= 0.0 ||

        horizon == 0 ||

        horizon != static_cast<std::size_t>(
            config_.horizon
        ) ||

        horizon >
            MPCPredictionSnapshot::kMaxHorizon ||

        result.predictedControls.size() != horizon ||

        references.empty() ||

        references.size() >
            MPCPredictionSnapshot::kMaxHorizon + 1) {

        return;
    }

    MPCPredictionSnapshot snapshot;

    snapshot.timestamp =
        simulationTime;

    snapshot.dt =
        config_.dt;

    auto copyState = [](

        const DynamicBicycleState& input,

        double time,

        MPCPredictionPoint& output

    ) noexcept -> bool {

        if (!std::isfinite(input.x) ||

            !std::isfinite(input.y) ||

            !std::isfinite(input.heading) ||

            !std::isfinite(input.vx) ||

            !std::isfinite(input.vy) ||

            !std::isfinite(input.yawRate)) {

            return false;
        }

        output.time = time;

        output.x = input.x;

        output.y = input.y;

        output.heading = input.heading;

        output.vx = input.vx;

        output.vy = input.vy;

        output.yawRate = input.yawRate;

        return true;
    };

    // State zero is the measured chassis state.

    if (!copyState(

            state,

            0.0,

            snapshot.states[0])) {

        return;
    }

    // Actual optimized shooting nodes.

    for (std::size_t i = 0;
         i < horizon;
         ++i) {

        const double time =

            static_cast<double>(i + 1) *

            config_.dt;

        if (!copyState(

                result.predictedStates[i],

                time,

                snapshot.states[i + 1])) {

            return;
        }

        const auto& control =
            result.predictedControls[i];

        if (!std::isfinite(control.steering) ||

            !std::isfinite(control.acceleration)) {

            return;
        }

        snapshot.controls[i] =
            control;
    }

    // Exact reference positions supplied to
    // the optimizer. No synthetic points.

    for (std::size_t i = 0;
         i < references.size();
         ++i) {

        if (!std::isfinite(references[i].x) ||

            !std::isfinite(references[i].y)) {

            return;
        }

        snapshot.references[i].x =
            references[i].x;

        snapshot.references[i].y =
            references[i].y;
    }

    snapshot.stateCount =
        horizon + 1;

    snapshot.controlCount =
        horizon;

    snapshot.referenceCount =
        references.size();

    snapshot.sequence =
        ++predictionSequence_;

    snapshot.valid = true;

    prediction_ = snapshot;
}
