#include <iomanip>
#include <fstream>
#include "MPCController.h"

#include "../models/BicycleStateAdapter.h"
#include "SteeringSecondOrder.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

MPCController::MPCController(
    const std::string& waypointFile,
    const MPCConfig& config
)
    : config_(config),
      trackReference_(waypointFile),
      optimizer_(config) {

    std::cout
        << "[MPC] Controller initialised\n"
        << "[MPC] Prediction horizon: "
        << config_.horizon << " steps\n"
        << "[MPC] Control interval: "
        << config_.dt << " seconds\n"
        << "[MPC] Track waypoints: "
        << trackReference_.waypointCount() << '\n';
}

void MPCController::update(
    const VehicleState& state,
    double simulationTime,
    double measuredSteering,
    double measuredSteeringRate
) {
    hasMeasuredSteering_ = std::isfinite(measuredSteering);

    if (hasMeasuredSteering_) {
        measuredSteering_ = measuredSteering;
    }
    measuredSteeringRate_ = std::isfinite(measuredSteeringRate)
        ? measuredSteeringRate : 0.0;

    if (!std::isfinite(simulationTime)) {
        steeringPredictionPending_ = false;
        hasValidControl_ = false;
        latestControl_ = {0.0, 0.0};
        return;
    }

    // Detect a simulation time reset.
    if (simulationTime < lastSolveTime_) {
        steeringPredictionPending_ = false;
        lastSolveTime_ =
            -std::numeric_limits<double>::infinity();

        hasValidControl_ = false;
        latestControl_ = {0.0, 0.0};
    }

    // Run MPC only once per configured control interval.
    if (simulationTime - lastSolveTime_
        < config_.dt - 1e-9) {
        return;
    }

    // Diagnostic-only: compare the prediction made at the
    // previous MPC update with current MuJoCo measurements.
    if (steeringPredictionPending_ && hasMeasuredSteering_) {
        const double elapsed =
            simulationTime - predictionStartTime_;

        const double angleError =
            measuredSteering_ - predictedSteering_;

        const double rateError =
            measuredSteeringRate_ - predictedSteeringRate_;

        std::cout
            << "[MPC STEERING MODEL CHECK]"
            << " t=" << simulationTime
            << " dt=" << elapsed
            << " predicted_rad=" << predictedSteering_
            << " actual_rad=" << measuredSteering_
            << " error_rad=" << angleError
            << " predicted_rate=" << predictedSteeringRate_
            << " actual_rate=" << measuredSteeringRate_
            << " rate_error=" << rateError
            << " dt_deviation="
            << (elapsed - config_.dt)
            << '\\n';
    }

    steeringPredictionPending_ = false;

    // Record the attempted update time even if solving fails,
    // so a failure does not trigger IPOPT every physics step.
    lastSolveTime_ = simulationTime;

    try {
        // Convert chassis-centre state to rear-axle state.
        const BicycleState bicycleState =
            toBicycleState(state);

        // Desired speed for initial MPC integration.
        const double targetSpeed =
            std::min(10.0, config_.maxSpeed);

        // Generate the next 20 racing-line references.
        const auto references = trackReference_.generate(
            bicycleState,
            config_,
            targetSpeed,
            simulationTime
        );

        // Solve the nonlinear MPC problem.
        const MPCResult result = optimizer_.solve(
              bicycleState,
              references,
              latestControl_.steering,
              hasMeasuredSteering_
                  ? measuredSteering_
                  : latestControl_.steering,
              measuredSteeringRate_
          );
        
        if (!result.success) {
            hasValidControl_ = false;
            latestControl_ = {0.0, 0.0};

            std::cerr
                << "[MPC] Optimisation failed; "
                << "using neutral controls\n";

            return;
        }


        // MPC_PREDICTION_CSV_INSTALLED
        // Read-only logging of the complete optimised horizon.
        // Each row represents one future prediction step.
        {
            static std::ofstream predictionLog(
                "logs/mpc_prediction_trajectory.csv"
            );
            static bool headerWritten = false;

            if (predictionLog.is_open()) {
                if (!headerWritten) {
                    predictionLog
                        << "solve_time_s,step,prediction_time_s,"
                        << "pred_x_m,pred_y_m,pred_heading_rad,"
                        << "pred_speed_mps,"
                        << "ref_x_m,ref_y_m,ref_heading_rad,"
                        << "ref_speed_mps,"
                        << "planned_steering_rad,planned_accel_mps2,"
                        << "applied_first_steering_rad,"
                        << "previous_steering_rad,"
                        << "measured_steering_rad,"
                        << "measured_steering_rate_rad_s\n";
                    headerWritten = true;
                }

                predictionLog << std::setprecision(10);

                for (std::size_t k = 0;
                     k < result.predictedStates.size() &&
                     k < result.predictedControls.size() &&
                     k < references.size(); ++k) {

                    const auto& predicted = result.predictedStates[k];
                    const auto& control = result.predictedControls[k];
                    const auto& reference = references[k];

                    predictionLog
                        << simulationTime << ','
                        << k << ','
                        << simulationTime + (k + 1) * config_.dt << ','
                        << predicted.x << ','
                        << predicted.y << ','
                        << predicted.heading << ','
                        << predicted.speed << ','
                        << reference.x << ','
                        << reference.y << ','
                        << reference.heading << ','
                        << reference.speed << ','
                        << control.steering << ','
                        << control.acceleration << ','
                        << result.control.steering << ','
                        << latestControl_.steering << ','
                        << measuredSteering_ << ','
                        << measuredSteeringRate_ << '\n';
                }
            }
        }

        // Apply only the first optimised control.
        // Remaining controls are future predictions.
        // Diagnose abrupt MPC steering changes.
        if (hasValidControl_) {
            const double steeringChange =
                result.control.steering - latestControl_.steering;
            
            std::cout
                << "[MPC STEERING SMOOTHNESS]"
                << " time=" << simulationTime
                << " previous=" << latestControl_.steering
                << " new=" << result.control.steering
                << " delta_rad=" << steeringChange
                << " rate_rad_s=" << steeringChange / config_.dt
                << '\n';

            if (std::abs(steeringChange) > 0.03) {
                std::cout
                    << "[MPC STEERING JUMP]"
                    << " time=" << simulationTime
                    << " previous=" << latestControl_.steering
                    << " new=" << result.control.steering
                    << " change=" << steeringChange
                    << std::endl;
            }
        }

        // Diagnostic-only next-step prediction.
        // This does not alter the optimised control.
        if (config_.enableSteeringDynamics &&
            hasMeasuredSteering_) {

            const SteeringSecondOrder model(
                config_.steeringNaturalFrequency,
                config_.steeringDampingRatio,
                config_.dt
            );

            model.step(
                measuredSteering_,
                measuredSteeringRate_,
                result.control.steering,
                predictedSteering_,
                predictedSteeringRate_
            );

            predictionStartTime_ = simulationTime;
            steeringPredictionPending_ = true;
        }

        latestControl_ = result.control;
        hasValidControl_ = true;

    } catch (const std::exception& error) {
        hasValidControl_ = false;
        latestControl_ = {0.0, 0.0};

        std::cerr
            << "[MPC] Controller error: "
            << error.what() << '\n';
    }
}

double MPCController::computeSteering(
    const VehicleState& state
) {
    (void)state;

    return hasValidControl_
        ? latestControl_.steering
        : 0.0;
}

double MPCController::computeTargetSpeed(
    const VehicleState& state,
    double maximumSpeed
) const {
    (void)state;

    return std::clamp(
        6.0,
        0.0,
        std::max(0.0, std::min(maximumSpeed, config_.maxSpeed))
    );
}

double MPCController::crossTrackError(
    const VehicleState& state
) const {
    try {
        const BicycleState bicycleState =
            toBicycleState(state);

        // Zero progression returns the nearest track point.
        const auto references = trackReference_.generate(
            bicycleState,
            config_,
            0.0
        );

        if (references.empty()) {
            return 0.0;
        }

        const auto& reference = references.front();

        // Recover chassis-centre track position.
        constexpr double rearAxleOffset = 1.8;

        const double referenceChassisX =
            reference.x +
            rearAxleOffset * std::cos(reference.heading);

        const double referenceChassisY =
            reference.y +
            rearAxleOffset * std::sin(reference.heading);

        return std::hypot(
            state.x - referenceChassisX,
            state.y - referenceChassisY
        );

    } catch (const std::exception&) {
        return 0.0;
    }
}
