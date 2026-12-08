#pragma once

#include <Eigen/Dense>

#include <cmath>
#include <cstddef>
#include <cstdint>

#include "EKFConfig.h"


namespace estimation {


// ==========================================
// State dimension
// ==========================================

inline constexpr int StateDimension =
    static_cast<int>(EKFConfig::StateDimension);


// ==========================================
// State indices
// ==========================================

enum StateIndex : int {

    PositionX = 0,

    PositionY = 1,

    Yaw = 2,

    VelocityX = 3,

    VelocityY = 4,

    BiasAx = 5,

    BiasAy = 6,

    BiasGz = 7
};


// ==========================================
// Fixed-size Eigen types
// ==========================================

using StateVector =
    Eigen::Matrix<
        double,
        StateDimension,
        1
    >;


using StateMatrix =
    Eigen::Matrix<
        double,
        StateDimension,
        StateDimension
    >;


using MeasurementJacobian =
    Eigen::Matrix<
        double,
        1,
        StateDimension
    >;


using KalmanGain =
    Eigen::Matrix<
        double,
        StateDimension,
        1
    >;


// ==========================================
// Estimated vehicle state
// ==========================================

struct EKFState {

    double timestamp = 0.0;

    std::uint64_t sequence = 0;

    bool valid = false;


    // Estimated state vector.

    StateVector state =
        StateVector::Zero();


    // State uncertainty.

    StateMatrix covariance =
        StateMatrix::Zero();


    // ======================================
    // State accessors
    // ======================================

    double x() const
    {
        return state(PositionX);
    }


    double y() const
    {
        return state(PositionY);
    }


    double yaw() const
    {
        return state(Yaw);
    }


    double vx() const
    {
        return state(VelocityX);
    }


    double vy() const
    {
        return state(VelocityY);
    }


    double biasAx() const
    {
        return state(BiasAx);
    }


    double biasAy() const
    {
        return state(BiasAy);
    }


    double biasGz() const
    {
        return state(BiasGz);
    }


    double speed() const
    {
        return std::hypot(vx(), vy());
    }


    bool allFinite() const
    {
        return std::isfinite(timestamp) &&
               state.allFinite() &&
               covariance.allFinite();
    }
};


// ==========================================
// IMU prediction input
// ==========================================

struct EKFIMUInput {

    double timestamp = 0.0;

    double ax = 0.0;

    double ay = 0.0;

    double gz = 0.0;

    bool valid = false;


    bool allFinite() const
    {
        return std::isfinite(timestamp) &&
               std::isfinite(ax) &&
               std::isfinite(ay) &&
               std::isfinite(gz);
    }
};


// ==========================================
// Individual wheel observation
// ==========================================

struct EKFWheelObservation {

    double timestamp = 0.0;

    // Wheel order: FL, FR, RL, RR.

    std::size_t wheelIndex = 0;


    // Measured circumferential velocity.

    double velocity = 0.0;


    // Actual steering angle of the wheel.

    double steeringAngle = 0.0;


    // Wheel position relative to the
    // vehicle reference origin.

    double positionX = 0.0;

    double positionY = 0.0;


    bool valid = false;


    bool allFinite() const
    {
        return
            wheelIndex < EKFConfig::WheelCount &&
            std::isfinite(timestamp) &&
            std::isfinite(velocity) &&
            std::isfinite(steeringAngle) &&
            std::isfinite(positionX) &&
            std::isfinite(positionY);
    }
};


// ==========================================
// Wheel correction diagnostics
// ==========================================

struct EKFMeasurementDiagnostics {

    double timestamp = 0.0;

    std::size_t wheelIndex = 0;

    double measuredVelocity = 0.0;

    double predictedVelocity = 0.0;

    double innovation = 0.0;

    double innovationVariance = 0.0;

    double measurementVariance = 0.0;

    double nis = 0.0;

    bool valid = false;

    bool accepted = false;

    bool rejectedByGating = false;
};


} // namespace estimation
