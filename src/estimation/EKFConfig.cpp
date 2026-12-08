#include "EKFConfig.h"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>


namespace {


// ==========================================
// Required YAML section
// ==========================================

YAML::Node requiredSection(
    const YAML::Node& parent,
    const std::string& key)
{
    const YAML::Node node = parent[key];

    if (!node || !node.IsMap()) {

        throw std::runtime_error(
            "Missing or invalid YAML section: " + key
        );
    }

    return node;
}


// ==========================================
// Required YAML parameter
// ==========================================

template<typename T>
T requiredValue(
    const YAML::Node& parent,
    const std::string& key)
{
    const YAML::Node node = parent[key];

    if (!node || !node.IsScalar()) {

        throw std::runtime_error(
            "Missing or invalid YAML parameter: " + key
        );
    }

    try {

        return node.as<T>();

    } catch (const YAML::Exception& e) {

        throw std::runtime_error(
            "Invalid value for '" + key +
            "': " + e.what()
        );
    }
}


// ==========================================
// Numerical validation helpers
// ==========================================

bool finitePositive(double value)
{
    return std::isfinite(value) && value > 0.0;
}


bool finiteNonNegative(double value)
{
    return std::isfinite(value) && value >= 0.0;
}


} // namespace


// ==========================================
// Load configuration
// ==========================================

bool EKFConfig::load(
    const std::string& filename,
    std::string& error)
{
    error.clear();

    try {

        const YAML::Node document =
            YAML::LoadFile(filename);

        const YAML::Node root =
            requiredSection(document, "ekf");

        EKFConfig candidate;


        // ==================================
        // General configuration
        // ==================================

        candidate.enabled =
            requiredValue<bool>(root, "enabled");

        const int dimension =
            requiredValue<int>(root, "state_dimension");

        if (dimension != static_cast<int>(StateDimension)) {

            throw std::runtime_error(
                "EKF state_dimension must be " +
                std::to_string(StateDimension)
            );
        }


        // ==================================
        // Timing
        // ==================================

        const auto timingNode =
            requiredSection(root, "timing");

        auto& timing = candidate.timing;

        timing.predictionFrequency =
            requiredValue<double>(
                timingNode, "prediction_frequency"
            );

        timing.wheelUpdateFrequency =
            requiredValue<double>(
                timingNode, "wheel_update_frequency"
            );

        timing.outputFrequency =
            requiredValue<double>(
                timingNode, "output_frequency"
            );

        timing.maxPredictionDt =
            requiredValue<double>(
                timingNode, "max_prediction_dt"
            );

        timing.timestampTolerance =
            requiredValue<double>(
                timingNode, "timestamp_tolerance"
            );


        // ==================================
        // Initialization
        // ==================================

        const auto initNode =
            requiredSection(root, "initialization");

        auto& init = candidate.initialization;

        init.frame =
            requiredValue<std::string>(initNode, "frame");

        init.x =
            requiredValue<double>(initNode, "x");

        init.y =
            requiredValue<double>(initNode, "y");

        init.yaw =
            requiredValue<double>(initNode, "yaw");

        init.vx =
            requiredValue<double>(initNode, "vx");

        init.vy =
            requiredValue<double>(initNode, "vy");

        init.biasAx =
            requiredValue<double>(initNode, "bias_ax");

        init.biasAy =
            requiredValue<double>(initNode, "bias_ay");

        init.biasGz =
            requiredValue<double>(initNode, "bias_gz");


        // ==================================
        // IMU configuration
        // ==================================

        const auto imuNode =
            requiredSection(root, "imu");

        candidate.imu.enabled =
            requiredValue<bool>(imuNode, "enabled");

        candidate.imu.useAccelerationX =
            requiredValue<bool>(
                imuNode, "use_acceleration_x"
            );

        candidate.imu.useAccelerationY =
            requiredValue<bool>(
                imuNode, "use_acceleration_y"
            );

        candidate.imu.useAngularVelocityZ =
            requiredValue<bool>(
                imuNode, "use_angular_velocity_z"
            );


        // ==================================
        // Wheel encoder configuration
        // ==================================

        const auto wheelNode =
            requiredSection(root, "wheel_encoders");

        candidate.wheelEncoders.enabled =
            requiredValue<bool>(wheelNode, "enabled");

        constexpr const char* wheelKeys[] = {
            "front_left",
            "front_right",
            "rear_left",
            "rear_right"
        };

        for (std::size_t i = 0; i < WheelCount; ++i) {

            candidate.wheelEncoders.active[i] =
                requiredValue<bool>(
                    wheelNode, wheelKeys[i]
                );
        }


        // ==================================
        // Initial covariance — P
        // ==================================

        const auto covarianceNode =
            requiredSection(root, "initial_covariance");

        constexpr const char* stateKeys[] = {
            "x",
            "y",
            "yaw",
            "vx",
            "vy",
            "bias_ax",
            "bias_ay",
            "bias_gz"
        };

        for (std::size_t i = 0;
             i < StateDimension;
             ++i) {

            candidate.initialCovariance[i] =
                requiredValue<double>(
                    covarianceNode, stateKeys[i]
                );
        }


        // ==================================
        // Process noise — Q parameters
        // ==================================

        const auto processNode =
            requiredSection(root, "process_noise");

        auto& process = candidate.processNoise;

        process.accelerationXVariance =
            requiredValue<double>(
                processNode,
                "acceleration_x_variance"
            );

        process.accelerationYVariance =
            requiredValue<double>(
                processNode,
                "acceleration_y_variance"
            );

        process.gyroscopeZVariance =
            requiredValue<double>(
                processNode,
                "gyroscope_z_variance"
            );

        process.accelerometerBiasPSD =
            requiredValue<double>(
                processNode,
                "accelerometer_bias_psd"
            );

        process.gyroscopeBiasPSD =
            requiredValue<double>(
                processNode,
                "gyroscope_bias_psd"
            );


        // ==================================
        // Measurement noise — R
        // ==================================

        const auto measurementNode =
            requiredSection(root, "measurement_noise");

        for (std::size_t i = 0; i < WheelCount; ++i) {

            const std::string key =
                std::string(wheelKeys[i]) + "_variance";

            candidate.measurementNoise.wheelVariance[i] =
                requiredValue<double>(
                    measurementNode, key
                );
        }


        // ==================================
        // Innovation gating
        // ==================================

        const auto gatingNode =
            requiredSection(root, "innovation_gating");

        candidate.innovationGating.enabled =
            requiredValue<bool>(gatingNode, "enabled");

        candidate.innovationGating.nisThreshold =
            requiredValue<double>(
                gatingNode, "nis_threshold"
            );


        // ==================================
        // Recording
        // ==================================

        const auto recordingNode =
            requiredSection(root, "recording");

        candidate.recording.enabled =
            requiredValue<bool>(
                recordingNode, "enabled"
            );

        candidate.recording.directory =
            requiredValue<std::string>(
                recordingNode, "directory"
            );

        const int flushInterval =
            requiredValue<int>(
                recordingNode, "flush_interval"
            );

        if (flushInterval < 0) {

            throw std::runtime_error(
                "flush_interval cannot be negative"
            );
        }

        candidate.recording.flushInterval =
            static_cast<std::size_t>(flushInterval);


        // ==================================
        // Visualization
        // ==================================

        const auto visualizationNode =
            requiredSection(root, "visualization");

        candidate.visualization.enabled =
            requiredValue<bool>(
                visualizationNode, "enabled"
            );

        candidate.visualization.historySeconds =
            requiredValue<double>(
                visualizationNode, "history_seconds"
            );


        // ==================================
        // Validate temporary configuration
        // ==================================

        if (!candidate.validate(error)) {

            error = filename + ": " + error;

            return false;
        }


        // Apply only after successful validation.

        *this = std::move(candidate);

        return true;

    } catch (const std::exception& e) {

        error =
            "Failed to load EKF configuration '" +
            filename + "': " + e.what();

        return false;
    }
}


// ==========================================
// Configuration validation
// ==========================================

bool EKFConfig::validate(
    std::string& error) const
{
    error.clear();

    auto fail = [&](const std::string& message) {

        error = message;

        return false;
    };


    // ======================================
    // Timing validation
    // ======================================

    if (!finitePositive(timing.predictionFrequency) ||
        !finitePositive(timing.wheelUpdateFrequency) ||
        !finitePositive(timing.outputFrequency)) {

        return fail(
            "Sensor and output frequencies must be finite "
            "and positive."
        );
    }

    if (!finitePositive(timing.maxPredictionDt)) {

        return fail(
            "max_prediction_dt must be finite and positive."
        );
    }

    if (!finiteNonNegative(timing.timestampTolerance)) {

        return fail(
            "timestamp_tolerance must be finite "
            "and non-negative."
        );
    }

    const double imuPeriod =
        1.0 / timing.predictionFrequency;

    const double wheelPeriod =
        1.0 / timing.wheelUpdateFrequency;

    const double outputPeriod =
        1.0 / timing.outputFrequency;

    if (!finitePositive(imuPeriod) ||
        !finitePositive(wheelPeriod) ||
        !finitePositive(outputPeriod)) {

        return fail(
            "Configured frequencies produce invalid periods."
        );
    }

    if (timing.maxPredictionDt < imuPeriod) {

        return fail(
            "max_prediction_dt is smaller than "
            "the nominal IMU sampling interval."
        );
    }

    if (timing.timestampTolerance >=
        std::min({imuPeriod, wheelPeriod, outputPeriod})) {

        return fail(
            "timestamp_tolerance must be smaller "
            "than the configured sampling periods."
        );
    }


    // ======================================
    // Initialization validation
    // ======================================

    if (initialization.frame != "local_odometry") {

        return fail(
            "Unsupported initialization frame: " +
            initialization.frame
        );
    }

    const double initialValues[] = {

        initialization.x,
        initialization.y,
        initialization.yaw,

        initialization.vx,
        initialization.vy,

        initialization.biasAx,
        initialization.biasAy,
        initialization.biasGz
    };

    for (double value : initialValues) {

        if (!std::isfinite(value)) {

            return fail(
                "Initial state contains a non-finite value."
            );
        }
    }


    // ======================================
    // Sensor configuration validation
    // ======================================

    if (enabled && !imu.enabled) {

        return fail(
            "The initial EKF implementation requires "
            "IMU prediction."
        );
    }

    if (enabled &&
        (!imu.useAccelerationX ||
         !imu.useAccelerationY ||
         !imu.useAngularVelocityZ)) {

        return fail(
            "The planar EKF requires Ax, Ay and Gz."
        );
    }

    if (wheelEncoders.enabled) {

        const bool anyActive =
            std::any_of(
                wheelEncoders.active.begin(),
                wheelEncoders.active.end(),
                [](bool active) {
                    return active;
                }
            );

        if (!anyActive) {

            return fail(
                "Wheel fusion is enabled but "
                "no wheel measurements are selected."
            );
        }
    }


    // ======================================
    // Initial covariance validation
    // ======================================

    for (std::size_t i = 0;
         i < StateDimension;
         ++i) {

        if (!finitePositive(initialCovariance[i])) {

            return fail(
                "Invalid initial covariance at index " +
                std::to_string(i)
            );
        }
    }


    // ======================================
    // Process noise validation
    // ======================================

    const double processValues[] = {

        processNoise.accelerationXVariance,
        processNoise.accelerationYVariance,
        processNoise.gyroscopeZVariance,
        processNoise.accelerometerBiasPSD,
        processNoise.gyroscopeBiasPSD
    };

    for (double value : processValues) {

        if (!finiteNonNegative(value)) {

            return fail(
                "Process noise must be finite "
                "and non-negative."
            );
        }
    }


    // ======================================
    // Measurement covariance validation
    // ======================================

    for (std::size_t i = 0; i < WheelCount; ++i) {

        if (!finitePositive(
                measurementNoise.wheelVariance[i])) {

            return fail(
                "Invalid wheel measurement variance "
                "at wheel index " + std::to_string(i)
            );
        }
    }


    // ======================================
    // Innovation gating validation
    // ======================================

    if (!finitePositive(
            innovationGating.nisThreshold)) {

        return fail(
            "NIS threshold must be finite and positive."
        );
    }


    // ======================================
    // Recording validation
    // ======================================

    if (recording.enabled) {

        if (recording.directory.empty()) {

            return fail(
                "EKF recording directory cannot be empty."
            );
        }

        if (recording.flushInterval == 0) {

            return fail(
                "EKF flush interval must be positive."
            );
        }
    }


    // ======================================
    // Visualization validation
    // ======================================

    if (visualization.enabled &&
        !finitePositive(
            visualization.historySeconds)) {

        return fail(
            "History duration must be finite "
            "and positive."
        );
    }

    return true;
}
