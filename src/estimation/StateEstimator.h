#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

#include "ExtendedKalmanFilter.h"
#include "../sensors/SensorTypes.h"


namespace estimation {


// ==========================================
// Estimator lifecycle and health
// ==========================================

enum class EstimatorStatus {

    Uninitialized,

    WaitingForIMU,

    Running,

    Degraded,

    Faulted
};


// ==========================================
// Estimator wheel geometry
//
// Independent of MuJoCo.
// Populated from VehicleGeometry later.
// ==========================================

struct EstimatorWheelGeometry {

    double positionX = 0.0;

    double positionY = 0.0;

    bool valid = false;
};


using EstimatorGeometry =
    std::array<
        EstimatorWheelGeometry,
        EKFConfig::WheelCount
    >;


// ==========================================
// Estimator execution statistics
// ==========================================

struct StateEstimatorStatistics {

    std::uint64_t imuSamplesReceived = 0;

    std::uint64_t wheelSamplesReceived = 0;

    std::uint64_t steeringSamplesReceived = 0;


    std::uint64_t imuSamplesProcessed = 0;

    std::uint64_t wheelSamplesProcessed = 0;


    std::uint64_t duplicateIMUSamples = 0;

    std::uint64_t duplicateWheelSamples = 0;


    std::uint64_t invalidIMUSamples = 0;

    std::uint64_t invalidWheelSamples = 0;

    std::uint64_t invalidSteeringSamples = 0;


    std::uint64_t synchronizationFailures = 0;

    std::uint64_t timestampRejections = 0;

    std::uint64_t staleIMURejections = 0;


    std::uint64_t predictionFailures = 0;

    std::uint64_t acceptedWheelCorrections = 0;

    std::uint64_t rejectedWheelCorrections = 0;

    std::uint64_t gatedWheelCorrections = 0;


    std::uint64_t outputCount = 0;

    std::uint64_t clockResets = 0;
};


// ==========================================
// StateEstimator
//
// Coordinates asynchronous sensor fusion.
//
// Does not access simulator ground truth.
// Does not depend directly on MuJoCo.
// ==========================================

class StateEstimator {

public:

    StateEstimator() = default;


    // ======================================
    // Configuration and initialization
    //
    // The EKF will initialize when the first
    // valid IMU measurement arrives.
    // ======================================

    bool initialize(
        const EKFConfig& config,
        const EstimatorGeometry& geometry,
        std::string& error
    );


    // ======================================
    // Full estimator reset
    // ======================================

    void reset();

    // Reset estimation after a confirmed
    // simulation clock discontinuity.
    // Preserves configuration and geometry.
    void resetClock();



    // ======================================
    // Process sensor events
    //
    // nullptr means no new measurement.
    //
    // An invalid sample can be supplied to
    // report a failed acquisition.
    //
    // All non-null inputs must belong to
    // the current sensor acquisition event.
    //
    // Returns true when a new estimator
    // output is published.
    // ======================================

    bool update(
        const IMUData* imu,
        const WheelEncoderData* encoder,
        const SteeringData* steering
    );


    // ======================================
    // State accessors
    // ======================================

    const EKFState& state() const noexcept
    {
        return filter_.state();
    }


    const EKFState& latestOutput() const noexcept
    {
        return latestOutput_;
    }


    EstimatorStatus status() const noexcept
    {
        return status_;
    }


    bool isConfigured() const noexcept
    {
        return configured_;
    }


    bool isInitialized() const noexcept
    {
        return filter_.isInitialized();
    }


    bool outputUpdated() const noexcept
    {
        return outputUpdated_;
    }


    // ======================================
    // Statistics
    // ======================================

    const StateEstimatorStatistics&
    statistics() const noexcept
    {
        return statistics_;
    }


    const EKFStatistics&
    filterStatistics() const noexcept
    {
        return filter_.statistics();
    }


    const EKFConfig&
    config() const noexcept
    {
        return config_;
    }


    const std::string&
    lastError() const noexcept
    {
        return lastError_;
    }


    // ======================================
    // Latest individual wheel diagnostics
    // ======================================

    const std::array<
        EKFMeasurementDiagnostics,
        EKFConfig::WheelCount
    >& wheelDiagnostics() const noexcept
    {
        return wheelDiagnostics_;
    }


private:

    // ======================================
    // Initialize filter on first IMU sample
    // ======================================

    bool initializeFilter(
        const IMUData& measurement
    );


    // ======================================
    // Process individual sensor events
    // ======================================

    bool processIMU(
        const IMUData& measurement
    );


    bool processWheelEncoders(
        const WheelEncoderData& encoder,
        const SteeringData* steering
    );


    // ======================================
    // Advance filter using held IMU input
    // ======================================

    bool predictTo(
        double targetTimestamp
    );


    // ======================================
    // Convert raw sensor measurements
    // into mathematical EKF inputs
    // ======================================

    static EKFIMUInput makeIMUInput(
        const IMUData& measurement
    );


    EKFWheelObservation makeWheelObservation(
        const WheelEncoderData& encoder,
        const SteeringData* steering,
        std::size_t wheelIndex
    ) const;


    // ======================================
    // Timestamp validation
    // ======================================

    bool timestampsMatch(
        double first,
        double second
    ) const;


    bool imuFreshAt(
        double timestamp
    ) const;


    // ======================================
    // Publish estimated state
    // ======================================

    bool publishOutput(
        double timestamp
    );


    // ======================================
    // Reset temporal state while preserving
    // configuration and vehicle geometry
    // ======================================

    void resetTemporalState();


    // ======================================
    // Mathematical engine
    // ======================================

    ExtendedKalmanFilter filter_;


    // ======================================
    // Configuration and geometry
    // ======================================

    EKFConfig config_;

    EstimatorGeometry geometry_{};


    // ======================================
    // Held IMU measurement
    // ======================================

    EKFIMUInput heldIMU_;

    bool hasHeldIMU_ = false;


    // ======================================
    // Sensor sequence tracking
    // ======================================

    std::uint64_t lastIMUSequence_ = 0;

    std::uint64_t lastWheelSequence_ = 0;


    // ======================================
    // Sensor timestamp tracking
    // ======================================

    double lastIMUTimestamp_ = -1.0;

    double lastWheelTimestamp_ = -1.0;

    double lastEventTimestamp_ = -1.0;


    // ======================================
    // Output scheduling
    // ======================================

    EKFState latestOutput_;

    double nextOutputTime_ = 0.0;

    std::uint64_t outputSequence_ = 0;

    bool outputUpdated_ = false;


    // ======================================
    // Individual wheel diagnostics
    // ======================================

    std::array<
        EKFMeasurementDiagnostics,
        EKFConfig::WheelCount
    > wheelDiagnostics_{};


    // ======================================
    // Estimator lifecycle and diagnostics
    // ======================================

    StateEstimatorStatistics statistics_;

    EstimatorStatus status_ =
        EstimatorStatus::Uninitialized;

    std::string lastError_;

    bool configured_ = false;
};


} // namespace estimation
