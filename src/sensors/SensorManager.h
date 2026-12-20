#pragma once

#include "IMUSensor.h"
#include "WheelEncoder.h"
#include "SteeringSensor.h"
#include "VehicleGeometry.h"
#include "LiDARSensor.h"
#include "LiDARWorker.h"

class SensorManager {
public:
    bool initialize(const mjModel* model);

    // Returns true only when a new valid IMU sample
    // is acquired. Existing behaviour is preserved.
    bool update(
        const mjData* data,
        double sensorTimestamp
    );

    void reset();

    // ==========================================
    // IMU interface
    // ==========================================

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

    // ==========================================
    // Wheel encoder interface
    // ==========================================

    const WheelEncoderData& latestWheelEncoder() const {
        return latestWheelEncoder_;
    }

    bool wheelEncoderAvailable() const {
        return wheelEncoder_.isInitialized();
    }

    bool wheelEncoderUpdated() const {
        return wheelEncoderUpdated_;
    }

    double wheelEncoderFrequency() const {
        return wheelEncoderFrequency_;
    }

    std::uint64_t wheelEncoderSampleCount() const {
        return wheelEncoderSampleCount_;
    }

    // ==========================================
    // Steering sensor interface
    // ==========================================

    const SteeringData& latestSteering() const {
        return latestSteering_;
    }

    bool steeringAvailable() const {
        return steeringSensor_.isInitialized();
    }

    bool steeringUpdated() const {
        return steeringUpdated_;
    }

    double steeringFrequency() const {
        return wheelEncoderFrequency_;
    }

    std::uint64_t steeringSampleCount() const {
        return steeringSampleCount_;
    }

    const VehicleGeometry& vehicleGeometry() const {
        return geometry_;
    }

    bool vehicleGeometryAvailable() const {
        return geometry_.isInitialized();
    }

    // ==========================================
    // LiDAR interface
    // ==========================================

    bool updateLiDAR(
        mjData* data,
        double sensorTimestamp
    );

    const LiDARData& latestLiDAR() const {
        return latestLiDAR_;
    }

    bool lidarAvailable() const {
        return lidar_.isInitialized();
    }

    bool lidarUpdated() const {
        return lidarUpdated_;
    }

    double lidarFrequency() const {
        return lidar_.isInitialized()
            ? lidar_.frequency()
            : 0.0;
    }

    std::uint64_t lidarSampleCount() const {
        return lidarSampleCount_;
    }

    const std::string& lidarLastError() const {
        return lidarLastError_;
    }

    const LiDARScanPose& latestLiDARScanPose() const
    {
        return latestLiDARPose_;
    }

    const LiDARConfig& lidarConfig() const
    {
        return lidar_.config();
    }

private:
    VehicleGeometry geometry_;

    IMUSensor imu_;
    WheelEncoder wheelEncoder_;
    SteeringSensor steeringSensor_;

    IMUData latestIMU_;
    WheelEncoderData latestWheelEncoder_;
    SteeringData latestSteering_;

    const double imuFrequency_ = 250.0;
    const double imuPeriod_ = 1.0 / imuFrequency_;

    const double wheelEncoderFrequency_ = 100.0;
    const double wheelEncoderPeriod_ =
        1.0 / wheelEncoderFrequency_;

    double nextIMUTime_ = 0.0;
    double nextWheelEncoderTime_ = 0.0;

    double lastUpdateTime_ = 0.0;

    bool clockInitialized_ = false;
    bool wheelEncoderUpdated_ = false;
    bool steeringUpdated_ = false;

    std::uint64_t imuSampleCount_ = 0;
    std::uint64_t wheelEncoderSampleCount_ = 0;
    std::uint64_t steeringSampleCount_ = 0;


    // ==========================================
    // LiDAR sensor and measurement
    // ==========================================

    LiDARSensor lidar_;

    LiDARData latestLiDAR_;
    LiDARScanPose latestLiDARPose_;
    std::string lidarLastError_;

    bool lidarAsyncEnabled_ = false;

    std::uint64_t lidarSubmitted_ = 0;
    std::uint64_t lidarSkipped_ = 0;
    std::uint64_t lidarWaitedSequence_ = 0;

    LiDARWorker lidarWorker_;

    // ==========================================
    // LiDAR scheduling
    // ==========================================

    double lidarPeriod_ = 0.0;

    double nextLiDARTime_ = 0.0;

    double lastLiDARUpdateTime_ = 0.0;

    bool lidarClockInitialized_ = false;

    bool lidarUpdated_ = false;

    std::uint64_t lidarSampleCount_ = 0;
};
