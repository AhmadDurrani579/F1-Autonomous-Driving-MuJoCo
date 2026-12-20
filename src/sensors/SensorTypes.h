#pragma once

#include "LiDARRayStatus.h"

#include <vector>
#include <string>
#include <cstdint>
#include <cstddef>
#include <array>

struct LiDARPoint {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;

    float range = 0.0f;

    std::uint16_t ring = 0;
    std::uint16_t column = 0;
};

enum class CorridorProbeStop : std::uint8_t { NotRequested, Invalid, Hit, RangeEnd };
struct CorridorProbeEvidence {
    bool requested=false;
    bool valid=false;
    double distance=0;
    double blockedStation=0;
    double returnDistance=0;
    int returnGeom=-1;
    CorridorProbeStop stop=CorridorProbeStop::NotRequested;
    bool routeAligned=false;
};

struct LiDARData {
    double timestamp = 0.0;
    std::uint64_t sequence = 0;

    std::string frameId = "lidar_link";

    int verticalChannels = 0;
    int horizontalSamples = 0;

    std::vector<LiDARPoint> points;
    std::vector<float> ranges;

    std::size_t totalRays = 0;
    std::size_t validPoints = 0;

    double acquisitionTimeMs = 0.0;

    bool valid = false;

    // Organized ray evidence.

    std::vector<LiDARRayStatus> rayStatuses;

    double rayMinimumRangeM = 0.0;

    double rayMaximumRangeM = 0.0;

    // Optional synchronized forward observations; never part of the
    // surround organized range/ring/column grid.
    std::vector<LiDARPoint> forwardPoints;
    std::size_t forwardRayCount = 0;
    bool forwardValid = false;
    std::vector<float> forwardRanges;
    std::vector<LiDARRayStatus> forwardRayStatuses;
    double forwardMaxRange = 0.0;
    // Exact world-aligned sample rays from the synchronized virtual forward sensor.
    CorridorProbeEvidence corridorProbe{};
};

struct LiDARScanPose {

    std::array<double, 3> position{};

    std::array<double, 9> rotation{
        1.0, 0.0, 0.0,
        0.0, 1.0, 0.0,
        0.0, 0.0, 1.0
    };

    double timestamp = 0.0;

    bool valid = false;
};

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
