#pragma once

#include "IMUSensor.h"

class SensorManager {
public:
    bool initialize(const mjModel* model);

    bool update(
        const mjData* data,
        double sensorTimestamp
    );

    void reset();

    const IMUData& latestIMU() const {
        return latestIMU_;
    }

    bool imuAvailable() const {
        return imu_.isInitialized();
    }

    double imuFrequency() const {
        return imuFrequency_;
    }

    std::uint64_t imuSampleCount() const {
        return imuSampleCount_;
    }

private:
    IMUSensor imu_;

    IMUData latestIMU_;

    const double imuFrequency_ = 250.0;
    const double imuPeriod_ = 1.0 / imuFrequency_;

    double nextIMUTime_ = 0.0;
    double lastUpdateTime_ = 0.0;

    bool clockInitialized_ = false;

    std::uint64_t imuSampleCount_ = 0;
};
