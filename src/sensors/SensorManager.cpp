#include "SensorManager.h"

#include <cmath>
#include <cstdio>

bool SensorManager::initialize(const mjModel* model)
{
    reset();

    const bool imuInitialized =
        imu_.initialize(model);

    const bool geometryInitialized =
        geometry_.initialize(model);

    if (geometryInitialized) {

        wheelEncoder_.initialize(
            model,
            geometry_
        );
    }

    steeringSensor_.initialize(model);

    // Preserve the existing IMU initialization
    // return-value contract.
    return imuInitialized;
}

bool SensorManager::update(
    const mjData* data,
    double sensorTimestamp
)
{
    wheelEncoderUpdated_ = false;
    steeringUpdated_ = false;

    if (!data ||
        !std::isfinite(sensorTimestamp)) {

        return false;
    }

    if (!imu_.isInitialized() &&
        !wheelEncoder_.isInitialized() &&
        !steeringSensor_.isInitialized()) {

        return false;
    }

    constexpr double epsilon = 1e-9;

    // ==========================================
    // Initialize clock or detect simulation reset
    // ==========================================

    if (!clockInitialized_ ||
        sensorTimestamp < lastUpdateTime_ - epsilon) {

        nextIMUTime_ = sensorTimestamp;
        nextWheelEncoderTime_ = sensorTimestamp;

        imuSampleCount_ = 0;
        wheelEncoderSampleCount_ = 0;
        steeringSampleCount_ = 0;

        latestIMU_ = IMUData{};
        latestWheelEncoder_ = WheelEncoderData{};
        latestSteering_ = SteeringData{};

        clockInitialized_ = true;
    }

    lastUpdateTime_ = sensorTimestamp;

    bool imuUpdated = false;

    // ==========================================
    // IMU acquisition: 250 Hz
    // ==========================================

    if (imu_.isInitialized() &&
        sensorTimestamp + epsilon >= nextIMUTime_) {

        // Advance schedule without artificial
        // catch-up measurements.
        do {
            nextIMUTime_ += imuPeriod_;
        } while (
            nextIMUTime_ <= sensorTimestamp + epsilon
        );

        IMUData measurement;

        if (imu_.read(
                data,
                sensorTimestamp,
                measurement
            )) {

            measurement.sequence = ++imuSampleCount_;

            latestIMU_ = measurement;

            imuUpdated = true;

        } else {

            latestIMU_ = measurement;
        }
    }

    // ==========================================
    // Wheel encoder acquisition: 100 Hz
    // ==========================================

    if ((wheelEncoder_.isInitialized() ||
         steeringSensor_.isInitialized()) &&
        sensorTimestamp + epsilon >=
            nextWheelEncoderTime_) {

        // Independent encoder sampling schedule.
        do {
            nextWheelEncoderTime_ +=
                wheelEncoderPeriod_;

        } while (
            nextWheelEncoderTime_ <=
                sensorTimestamp + epsilon
        );

        // ======================================
        // Wheel encoder measurements
        // ======================================

        if (wheelEncoder_.isInitialized()) {

            WheelEncoderData measurement;

            if (wheelEncoder_.read(
                    data,
                    sensorTimestamp,
                    measurement
                )) {

                measurement.sequence =
                    ++wheelEncoderSampleCount_;

                latestWheelEncoder_ = measurement;

                wheelEncoderUpdated_ = true;

            } else {

                latestWheelEncoder_ = measurement;
            }
        }


        // ======================================
        // Steering angle measurements
        //
        // Same sampling event and timestamp
        // as wheel encoder acquisition.
        // ======================================

        if (steeringSensor_.isInitialized()) {

            SteeringData measurement =
                steeringSensor_.read(
                    data,
                    sensorTimestamp
                );

            if (measurement.valid) {

                measurement.sequence =
                    ++steeringSampleCount_;

                steeringUpdated_ = true;
            }

            latestSteering_ = measurement;

            // F1_STEERING_SYNC_DIAGNOSTICS

            if (steeringUpdated_ &&
                steeringSampleCount_ % 100 == 1) {

                const bool synchronized =
                    wheelEncoderUpdated_ &&
                    latestWheelEncoder_.valid &&
                    std::abs(
                        latestSteering_.timestamp -
                        latestWheelEncoder_.timestamp
                    ) <= epsilon;

                std::printf(
                    "[F1 STEERING] "
                    "t=%.6f "
                    "samples=%llu "
                    "encoder_samples=%llu "
                    "fl=%.6f rad "
                    "fr=%.6f rad "
                    "dt=%.9f s "
                    "valid=%d "
                    "sync=%d\n",

                    latestSteering_.timestamp,

                    static_cast<unsigned long long>(
                        steeringSampleCount_
                    ),

                    static_cast<unsigned long long>(
                        wheelEncoderSampleCount_
                    ),

                    latestSteering_.frontLeftAngle,
                    latestSteering_.frontRightAngle,

                    latestSteering_.timestamp -
                    latestWheelEncoder_.timestamp,

                    static_cast<int>(
                        latestSteering_.valid
                    ),

                    static_cast<int>(
                        synchronized
                    )
                );
            }

        }
    }

    // Existing Studio integration expects true
    // only for a newly acquired IMU sample.
    return imuUpdated;
}

void SensorManager::reset()
{
    imu_.reset();
    wheelEncoder_.reset();
    steeringSensor_.reset();

    geometry_.reset();

    latestIMU_ = IMUData{};
    latestWheelEncoder_ = WheelEncoderData{};
    latestSteering_ = SteeringData{};

    nextIMUTime_ = 0.0;
    nextWheelEncoderTime_ = 0.0;

    lastUpdateTime_ = 0.0;

    clockInitialized_ = false;
    wheelEncoderUpdated_ = false;
    steeringUpdated_ = false;

    imuSampleCount_ = 0;
    wheelEncoderSampleCount_ = 0;
    steeringSampleCount_ = 0;
}
