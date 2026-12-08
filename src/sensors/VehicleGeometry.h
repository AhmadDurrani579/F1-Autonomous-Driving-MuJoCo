#pragma once

#include <array>
#include <cstddef>

#include <mujoco/mujoco.h>

#include "SensorTypes.h"

struct WheelGeometry {

    // Wheel centre relative to chassis origin (m).
    Vector3 position;

    // Nominal rolling radius (m).
    double radius = 0.0;

    int bodyId = -1;
    int jointId = -1;
    int collisionGeomId = -1;

    bool valid = false;
};

class VehicleGeometry {
public:

    static constexpr std::size_t WheelCount = 4;

    VehicleGeometry() = default;

    bool initialize(const mjModel* model);

    void reset();

    bool isInitialized() const {
        return initialized_;
    }

    const std::array<WheelGeometry, WheelCount>&
    wheels() const {
        return wheels_;
    }

    double wheelbase() const {
        return wheelbase_;
    }

    double frontTrackWidth() const {
        return frontTrackWidth_;
    }

    double rearTrackWidth() const {
        return rearTrackWidth_;
    }

private:

    // Wheel order: FL, FR, RL, RR.
    std::array<WheelGeometry, WheelCount> wheels_{};

    int chassisBodyId_ = -1;

    double wheelbase_ = 0.0;

    double frontTrackWidth_ = 0.0;

    double rearTrackWidth_ = 0.0;

    bool initialized_ = false;
};
