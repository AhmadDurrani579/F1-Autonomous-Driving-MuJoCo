#pragma once

#include <cstdint>
#include <array>

struct Vector3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

struct IMUData {
    double timestamp = 0.0;

    std::uint64_t sequence = 0;

    // Specific force in sensor frame (m/s^2).
    Vector3 linearAcceleration;

    // Angular velocity in sensor frame (rad/s).
    Vector3 angularVelocity;

    bool valid = false;
};


struct WheelContactData {
    int activeContacts = 0;
    int detectedContacts = 0;
    double normalForce = 0.0;
    double tangentialForce = 0.0;
};

struct GroundTruthData {
    double timestamp = 0.0;

    // Chassis position in world coordinates.
    Vector3 position;

    // Roll, pitch, yaw in radians.
    Vector3 orientation;

    // Chassis velocities in body coordinates.
    Vector3 linearVelocity;
    Vector3 angularVelocity;

    double steeringFL = 0.0;
    double steeringFR = 0.0;

    // Wheel order: FL, FR, RL, RR.
    std::array<WheelContactData, 4> wheels{};

    bool stateValid = false;
    bool contactsValid = false;
};


struct WheelMeasurement {
    // Joint angular position (rad).
    double angularPosition = 0.0;

    // Joint angular velocity (rad/s).
    double angularVelocity = 0.0;

    // Nominal circumferential velocity (m/s).
    // This is not necessarily vehicle ground speed.
    double linearVelocity = 0.0;

    bool valid = false;
};

struct WheelEncoderData {
    double timestamp = 0.0;

    std::uint64_t sequence = 0;

    // Wheel order: FL, FR, RL, RR.
    std::array<WheelMeasurement, 4> wheels{};

    bool valid = false;
};


// ==========================================
// Front steering angle measurements
//
// Angles are expressed in radians.
// Positive rotation follows the vehicle
// body-frame Z-axis convention.
// ==========================================

struct SteeringData {

    double timestamp = 0.0;

    std::uint64_t sequence = 0;

    double frontLeftAngle = 0.0;

    double frontRightAngle = 0.0;

    bool valid = false;
};
