#pragma once

#include <array>
#include <cstddef>
#include <string>

struct EKFConfig {

    static constexpr std::size_t StateDimension = 8;
    static constexpr std::size_t WheelCount = 4;

    bool enabled = false;

    // ==========================================
    // Timing configuration
    // ==========================================

    struct Timing {

        double predictionFrequency = 0.0;

        double wheelUpdateFrequency = 0.0;

        double outputFrequency = 0.0;

        double maxPredictionDt = 0.0;

        double timestampTolerance = 0.0;

    } timing;


    // ==========================================
    // Initial state
    // ==========================================

    struct Initialization {

        std::string frame;

        double x = 0.0;
        double y = 0.0;
        double yaw = 0.0;

        double vx = 0.0;
        double vy = 0.0;

        double biasAx = 0.0;
        double biasAy = 0.0;
        double biasGz = 0.0;

    } initialization;


    // ==========================================
    // IMU configuration
    // ==========================================

    struct IMU {

        bool enabled = false;

        bool useAccelerationX = false;

        bool useAccelerationY = false;

        bool useAngularVelocityZ = false;

    } imu;


    // ==========================================
    // Wheel encoder configuration
    // ==========================================

    struct WheelEncoders {

        bool enabled = false;

        // Wheel order: FL, FR, RL, RR.
        std::array<bool, WheelCount> active{};

    } wheelEncoders;


    // ==========================================
    // Initial state covariance — P
    // ==========================================

    // Order:
    // x, y, yaw, vx, vy, biasAx, biasAy, biasGz.

    std::array<double, StateDimension>
        initialCovariance{};


    // ==========================================
    // Process noise parameters — Q
    // ==========================================

    struct ProcessNoise {

        double accelerationXVariance = 0.0;

        double accelerationYVariance = 0.0;

        double gyroscopeZVariance = 0.0;

        double accelerometerBiasPSD = 0.0;

        double gyroscopeBiasPSD = 0.0;

    } processNoise;


    // ==========================================
    // Measurement noise — R
    // ==========================================

    struct MeasurementNoise {

        // Wheel order: FL, FR, RL, RR.
        // Units: (m/s)^2.

        std::array<double, WheelCount>
            wheelVariance{};

    } measurementNoise;


    // ==========================================
    // Innovation gating
    // ==========================================

    struct InnovationGating {

        bool enabled = false;

        double nisThreshold = 0.0;

    } innovationGating;


    // ==========================================
    // CSV recording
    // ==========================================

    struct Recording {

        bool enabled = false;

        std::string directory;

        std::size_t flushInterval = 0;

    } recording;


    // ==========================================
    // Live visualization
    // ==========================================

    struct Visualization {

        bool enabled = false;

        double historySeconds = 0.0;

    } visualization;


    // ==========================================
    // Configuration interface
    // ==========================================

    bool load(
        const std::string& filename,
        std::string& error
    );

    bool validate(
        std::string& error
    ) const;

};
