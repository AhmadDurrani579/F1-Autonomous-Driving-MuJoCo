#include "SensorManager.h"

#include <cmath>

bool SensorManager::initialize(const mjModel* model)
{
    reset();

    return imu_.initialize(model);
}

bool SensorManager::update(
    const mjData* data,
    double sensorTimestamp
)
{
    if (!data ||
        !imu_.isInitialized() ||
        !std::isfinite(sensorTimestamp)) {
        return false;
    }

    constexpr double epsilon = 1e-9;

    // Initialize the sampling clock or detect
    // a simulation time reset.
    if (!clockInitialized_ ||
        sensorTimestamp < lastUpdateTime_ - epsilon) {

        nextIMUTime_ = sensorTimestamp;
        imuSampleCount_ = 0;
        latestIMU_ = IMUData{};
        clockInitialized_ = true;
    }

    lastUpdateTime_ = sensorTimestamp;

    // The next IMU sample is not yet due.
    if (sensorTimestamp + epsilon < nextIMUTime_) {
        return false;
    }

    // Advance the schedule without generating
    // artificial catch-up measurements.
    do {
        nextIMUTime_ += imuPeriod_;
    } while (
        nextIMUTime_ <= sensorTimestamp + epsilon
    );

    IMUData measurement;

    if (!imu_.read(
            data,
            sensorTimestamp,
            measurement
        )) {

        latestIMU_ = measurement;
        return false;
    }

    measurement.sequence = ++imuSampleCount_;

    latestIMU_ = measurement;

    return true;
}

void SensorManager::reset()
{
    imu_.reset();

    latestIMU_ = IMUData{};

    nextIMUTime_ = 0.0;
    lastUpdateTime_ = 0.0;

    clockInitialized_ = false;

    imuSampleCount_ = 0;
}
