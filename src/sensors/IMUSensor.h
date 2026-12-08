#pragma once

#include <mujoco/mujoco.h>

#include "SensorTypes.h"

class IMUSensor {
public:
    IMUSensor() = default;

    bool initialize(const mjModel* model);

    bool read(
        const mjData* data,
        double timestamp,
        IMUData& output
    ) const;

    void reset();

    bool isInitialized() const {
        return initialized_;
    }

private:
    int accelerometerId_ = -1;
    int gyroscopeId_ = -1;

    int accelerometerAddress_ = -1;
    int gyroscopeAddress_ = -1;

    bool initialized_ = false;
};
