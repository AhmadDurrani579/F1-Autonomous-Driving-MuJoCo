#pragma once

#include <array>
#include <cstddef>
#include <mujoco/mujoco.h>

#include "SensorTypes.h"
#include "VehicleGeometry.h"

class WheelEncoder {
public:
    WheelEncoder() = default;

    bool initialize(
        const mjModel* model,
        const VehicleGeometry& geometry
    );

    bool read(
        const mjData* data,
        double timestamp,
        WheelEncoderData& output
    ) const;

    void reset();

    bool isInitialized() const {
        return initialized_;
    }

    static constexpr std::size_t WheelCount = 4;

private:
    std::array<int, WheelCount> positionIds_{
        -1, -1, -1, -1
    };

    std::array<int, WheelCount> velocityIds_{
        -1, -1, -1, -1
    };

    std::array<int, WheelCount> positionAddresses_{
        -1, -1, -1, -1
    };

    std::array<int, WheelCount> velocityAddresses_{
        -1, -1, -1, -1
    };

    // Nominal radii retrieved from VehicleGeometry.
    std::array<double, WheelCount> wheelRadii_{};

    bool initialized_ = false;
};
