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
