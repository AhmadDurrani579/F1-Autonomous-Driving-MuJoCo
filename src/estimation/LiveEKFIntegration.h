#pragma once

#include "EKFRecorder.h"
#include "EKFHistoryBuffer.h"
#include "../sensors/SensorManager.h"

#include <cmath>
#include <cstdio>
#include <string>

namespace estimation {

class LiveEKFIntegration {

public:

    bool initialize(const SensorManager& sensors)
    {
        reset();

        EKFConfig config;

        std::string error;

        if (!config.load("config/ekf.yaml", error)) {

            std::printf(
                "[F1 EKF] Configuration error: %s\n",
                error.c_str()
            );

            return false;
        }

        if (!config.enabled) {

            std::printf("[F1 EKF] Disabled by configuration\n");

            return false;
        }


        // Verify required sensors.

        if (!sensors.imuAvailable() ||
            !sensors.wheelEncoderAvailable() ||
            !sensors.vehicleGeometryAvailable()) {

            std::printf(
                "[F1 EKF] Required sensors unavailable\n"
            );

            return false;
        }

        const bool frontEnabled =
            config.wheelEncoders.active[0] ||
            config.wheelEncoders.active[1];

        if (frontEnabled &&
            !sensors.steeringAvailable()) {

            std::printf(
                "[F1 EKF] Steering sensor unavailable\n"
            );

            return false;
        }


        // Verify actual sensor frequencies.

        if (std::abs(
                config.timing.predictionFrequency -
                sensors.imuFrequency()
            ) > 1e-9 ||
            std::abs(
                config.timing.wheelUpdateFrequency -
                sensors.wheelEncoderFrequency()
            ) > 1e-9 ||
            (frontEnabled &&
             std::abs(
                 config.timing.wheelUpdateFrequency -
                 sensors.steeringFrequency()
             ) > 1e-9)) {

            std::printf(
                "[F1 EKF] Sensor frequency mismatch\n"
            );

            return false;
        }


        // Extract actual vehicle geometry.

        EstimatorGeometry geometry{};

        const auto& wheels =
            sensors.vehicleGeometry().wheels();

        for (std::size_t i = 0;
             i < EKFConfig::WheelCount;
             ++i) {

            geometry[i].positionX =
                wheels[i].position.x;

            geometry[i].positionY =
                wheels[i].position.y;

            geometry[i].valid =
                wheels[i].valid;
        }


        // Configure estimator.

        if (!estimator_.initialize(
                config, geometry, error)) {

            std::printf(
                "[F1 EKF] Initialization error: %s\n",
                error.c_str()
            );

            return false;
        }

        enabled_ = true;

        std::printf(
            "[F1 EKF] Shadow mode initialized\n"
        );

        std::printf(
            "[F1 EKF] IMU=%.0f Hz Wheel=%.0f Hz "
            "Output=%.0f Hz\n",
            config.timing.predictionFrequency,
            config.timing.wheelUpdateFrequency,
            config.timing.outputFrequency
        );

        for (std::size_t i = 0;
             i < EKFConfig::WheelCount;
             ++i) {

            std::printf(
                "[F1 EKF] Wheel %zu x=%.6f y=%.6f "
                "enabled=%d\n",
                i,
                geometry[i].positionX,
                geometry[i].positionY,
                static_cast<int>(
                    config.wheelEncoders.active[i]
                )
            );
        }


        // Start a new recording session.

        if (config.recording.enabled) {

            if (recorder_.start(config)) {

                std::printf(
                    "[F1 EKF] Recording: %s\n",
                    recorder_.path().c_str()
                );

            } else {

                recorder_.stop();

                std::printf(
                    "[F1 EKF] Recording failed\n"
                );
            }
        }

        return true;
    }


    void reset()
    {
        recorder_.stop();

        history_.clear();

        estimator_.reset();

        enabled_ = false;

        previousStatus_ =
            EstimatorStatus::Uninitialized;
    }


    bool update(
        const SensorManager& sensors,
        bool imuUpdated,
        bool encoderUpdated,
        const GroundTruthData& groundTruth)
    {
        if (!enabled_)
            return false;


        // Pass only newly acquired measurements.

        const IMUData* imu =
            imuUpdated
            ? &sensors.latestIMU()
            : nullptr;

        const WheelEncoderData* encoder =
            encoderUpdated
            ? &sensors.latestWheelEncoder()
            : nullptr;

        const SteeringData* steering =
            encoderUpdated &&
            sensors.steeringUpdated()
            ? &sensors.latestSteering()
            : nullptr;

        if (imu == nullptr &&
            encoder == nullptr)
            return false;


        // Ground truth is NOT passed into the EKF.

        const bool published =
            estimator_.update(
                imu,
                encoder,
                steering
            );


        // Report lifecycle transitions.

        const auto status =
            estimator_.status();

        if (status != previousStatus_) {

            std::printf(
                "[F1 EKF STATUS] %s -> %s %s\n",
                statusName(previousStatus_),
                statusName(status),
                estimator_.lastError().c_str()
            );

            previousStatus_ = status;
        }

        if (!published)
            return false;

        if (estimator_.config().visualization.enabled) {
            history_.push(estimator_, groundTruth);
        }


        // Record synchronized output and ground truth.

        if (recorder_.isRecording()) {

            if (!recorder_.record(
                    estimator_,
                    groundTruth)) {

                std::printf(
                    "[F1 EKF] CSV write failure\n"
                );

                recorder_.stop();
            }
        }


        // Approximately 1 Hz terminal diagnostics.

        const auto& state =
            estimator_.latestOutput();

        if (state.sequence % 100 == 1) {

            const auto& stats =
                estimator_.statistics();

            std::printf(
                "[F1 EKF] t=%.3f seq=%llu "
                "x=%.4f y=%.4f yaw=%.5f "
                "vx=%.4f vy=%.4f speed=%.4f "
                "accepted=%llu gated=%llu "
                "status=%s\n",
                state.timestamp,
                static_cast<unsigned long long>(
                    state.sequence
                ),
                state.x(),
                state.y(),
                state.yaw(),
                state.vx(),
                state.vy(),
                state.speed(),
                static_cast<unsigned long long>(
                    stats.acceptedWheelCorrections
                ),
                static_cast<unsigned long long>(
                    stats.gatedWheelCorrections
                ),
                statusName(status)
            );
        }

        return true;
    }


    const StateEstimator& estimator() const noexcept
    {
        return estimator_;
    }


    const EKFHistoryBuffer& history() const noexcept
    {
        return history_;
    }


    bool enabled() const noexcept
    {
        return enabled_;
    }


    static const char* statusName(
        EstimatorStatus status)
    {
        switch (status) {

            case EstimatorStatus::Uninitialized:
                return "Uninitialized";

            case EstimatorStatus::WaitingForIMU:
                return "WaitingForIMU";

            case EstimatorStatus::Running:
                return "Running";

            case EstimatorStatus::Degraded:
                return "Degraded";

            case EstimatorStatus::Faulted:
                return "Faulted";
        }

        return "Unknown";
    }


private:

    StateEstimator estimator_;

    EKFRecorder recorder_;

    // F1_EKF_HISTORY_INTEGRATION
    EKFHistoryBuffer history_;

    bool enabled_ = false;

    EstimatorStatus previousStatus_ =
        EstimatorStatus::Uninitialized;
};

} // namespace estimation
