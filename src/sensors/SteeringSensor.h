#pragma once

#include <mujoco/mujoco.h>

#include <cstdint>

#include "SensorTypes.h"


class SteeringSensor {

public:

    SteeringSensor() = default;


    // ======================================
    // Initialize steering sensors
    // ======================================

    bool initialize(
        const mjModel* model
    );


    // ======================================
    // Read actual steering measurements
    // ======================================

    SteeringData read(
        const mjData* data,
        double timestamp
    );


    // ======================================
    // Reset sensor state
    // ======================================

    void reset();


    // ======================================
    // Sensor readiness
    // ======================================

    bool isInitialized() const noexcept
    {
        return initialized_;
    }


    // ======================================
    // Successful sample count
    // ======================================

    std::uint64_t sampleCount() const noexcept
    {
        return sampleCount_;
    }


private:

    // ======================================
    // MuJoCo sensor IDs
    // ======================================

    int frontLeftSensorId_ = -1;

    int frontRightSensorId_ = -1;


    // ======================================
    // Cached sensor data addresses
    // ======================================

    int frontLeftAddress_ = -1;

    int frontRightAddress_ = -1;


    // ======================================
    // Sensor lifecycle
    // ======================================

    bool initialized_ = false;


    // ======================================
    // Sample tracking
    // ======================================

    std::uint64_t sampleCount_ = 0;

};
