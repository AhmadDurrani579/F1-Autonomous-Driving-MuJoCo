#pragma once

#include <cstdint>
#include <string>

#include "EKFConfig.h"
#include "EKFState.h"


namespace estimation {


// ==========================================
// EKF execution statistics
// ==========================================

struct EKFStatistics {

    std::uint64_t predictionCount = 0;

    std::uint64_t failedPredictions = 0;

    std::uint64_t correctionAttempts = 0;

    std::uint64_t acceptedCorrections = 0;

    std::uint64_t rejectedCorrections = 0;

    std::uint64_t gatedCorrections = 0;

    std::uint64_t invalidMeasurements = 0;

    std::uint64_t disabledMeasurements = 0;

    std::uint64_t timestampRejections = 0;

    std::uint64_t numericalFailures = 0;
};


// ==========================================
// Extended Kalman Filter
// ==========================================

class ExtendedKalmanFilter {

public:

    ExtendedKalmanFilter() = default;


    // ======================================
    // Initialization and reset
    // ======================================

    bool initialize(
        const EKFConfig& config,
        double initialTimestamp,
        std::string& error
    );

    void reset();


    // ======================================
    // Nonlinear prediction
    //
    // input contains the IMU values held
    // over the propagation interval.
    //
    // targetTimestamp specifies the time
    // to which the state must advance.
    // ======================================

    bool predict(
        const EKFIMUInput& input,
        double targetTimestamp
    );


    // ======================================
    // Scalar wheel measurement correction
    //
    // The observation timestamp must match
    // the current filter state timestamp.
    //
    // measuredGz is the latest available
    // raw gyroscope Z measurement.
    //
    // Returns true only when a correction
    // is successfully applied.
    // ======================================

    bool correctWheel(
        const EKFWheelObservation& observation,
        double measuredGz
    );


    // ======================================
    // State accessors
    // ======================================

    const EKFState& state() const noexcept
    {
        return state_;
    }


    const EKFConfig& config() const noexcept
    {
        return config_;
    }


    bool isInitialized() const noexcept
    {
        return initialized_;
    }


    const EKFStatistics& statistics() const noexcept
    {
        return statistics_;
    }


    const EKFMeasurementDiagnostics&
    lastMeasurementDiagnostics() const noexcept
    {
        return lastMeasurementDiagnostics_;
    }


private:

    friend struct EKFMathTestAccess;

    // ======================================
    // Nonlinear state transition
    //
    // x_next = f(x, u, dt)
    // ======================================

    static StateVector transitionModel(
        const StateVector& state,
        const EKFIMUInput& input,
        double dt
    );


    // ======================================
    // State transition Jacobian
    //
    // F = df / dx
    // ======================================

    static StateMatrix transitionJacobian(
        const StateVector& state,
        const EKFIMUInput& input,
        double dt
    );


    // ======================================
    // Discrete process noise covariance
    //
    // Q = Q(state, input, dt)
    // ======================================

    StateMatrix processCovariance(
        const StateVector& state,
        const EKFIMUInput& input,
        double dt
    ) const;


    // ======================================
    // Nonlinear wheel measurement model
    //
    // z_expected = h(x)
    // ======================================

    static double wheelMeasurementModel(
        const StateVector& state,
        const EKFWheelObservation& observation,
        double measuredGz
    );


    // ======================================
    // Wheel measurement Jacobian
    //
    // H = dh / dx
    // ======================================

    static MeasurementJacobian
    wheelMeasurementJacobian(
        const EKFWheelObservation& observation
    );


    // ======================================
    // Angle normalization
    //
    // Normalize heading to [-pi, pi).
    // ======================================

    static double normalizeAngle(
        double angle
    );


    // ======================================
    // Covariance numerical handling
    // ======================================

    static void symmetrizeCovariance(
        StateMatrix& covariance
    );


    static bool covarianceValid(
        const StateMatrix& covariance
    );


    // ======================================
    // Timestamp validation
    // ======================================

    bool timestampsMatch(
        double first,
        double second
    ) const;


    // ======================================
    // Internal configuration
    // ======================================

    EKFConfig config_;


    // ======================================
    // Current estimated state
    // ======================================

    EKFState state_;


    // ======================================
    // Execution diagnostics
    // ======================================

    EKFStatistics statistics_;

    EKFMeasurementDiagnostics
        lastMeasurementDiagnostics_;


    // ======================================
    // Lifecycle
    // ======================================

    bool initialized_ = false;

};


} // namespace estimation
