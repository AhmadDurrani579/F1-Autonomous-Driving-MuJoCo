#include "WheelEncoder.h"

#include <cmath>

namespace {

constexpr std::array<const char*, 4> PositionNames{
    "encoder_fl_pos",
    "encoder_fr_pos",
    "encoder_rl_pos",
    "encoder_rr_pos"
};

constexpr std::array<const char*, 4> VelocityNames{
    "encoder_fl_vel",
    "encoder_fr_vel",
    "encoder_rl_vel",
    "encoder_rr_vel"
};

}  // namespace

bool WheelEncoder::initialize(
    const mjModel* model,
    const VehicleGeometry& geometry
) {
    reset();

    if (model == nullptr ||
        !geometry.isInitialized()) {

        return false;
    }

    for (std::size_t i = 0;
         i < WheelCount;
         ++i) {

        const auto& wheel = geometry.wheels()[i];

        if (!wheel.valid ||
            !std::isfinite(wheel.radius) ||
            wheel.radius <= 0.0) {

            reset();
            return false;
        }

        wheelRadii_[i] = wheel.radius;
    }

    for (std::size_t i = 0; i < WheelCount; ++i) {

        positionIds_[i] = mj_name2id(
            model,
            mjOBJ_SENSOR,
            PositionNames[i]
        );

        velocityIds_[i] = mj_name2id(
            model,
            mjOBJ_SENSOR,
            VelocityNames[i]
        );

        if (positionIds_[i] < 0 ||
            velocityIds_[i] < 0) {

            reset();
            return false;
        }

        const int posId = positionIds_[i];
        const int velId = velocityIds_[i];

        if (model->sensor_type[posId] !=
                mjSENS_JOINTPOS ||
            model->sensor_type[velId] !=
                mjSENS_JOINTVEL) {

            reset();
            return false;
        }

        if (model->sensor_dim[posId] != 1 ||
            model->sensor_dim[velId] != 1) {

            reset();
            return false;
        }

        positionAddresses_[i] =
            model->sensor_adr[posId];

        velocityAddresses_[i] =
            model->sensor_adr[velId];

        if (positionAddresses_[i] < 0 ||
            velocityAddresses_[i] < 0 ||
            positionAddresses_[i] >=
                model->nsensordata ||
            velocityAddresses_[i] >=
                model->nsensordata) {

            reset();
            return false;
        }
    }

    initialized_ = true;

    return true;
}

bool WheelEncoder::read(
    const mjData* data,
    double timestamp,
    WheelEncoderData& output
) const {

    output = WheelEncoderData{};

    if (!initialized_ ||
        data == nullptr ||
        data->sensordata == nullptr ||
        !std::isfinite(timestamp)) {

        return false;
    }

    WheelEncoderData sample;

    sample.timestamp = timestamp;

    for (std::size_t i = 0; i < WheelCount; ++i) {

        const double position =
            data->sensordata[positionAddresses_[i]];

        const double velocity =
            data->sensordata[velocityAddresses_[i]];

        if (!std::isfinite(position) ||
            !std::isfinite(velocity)) {

            return false;
        }

        auto& wheel = sample.wheels[i];

        wheel.angularPosition = position;

        wheel.angularVelocity = velocity;

        wheel.linearVelocity =
            wheelRadii_[i] * velocity;

        if (!std::isfinite(wheel.linearVelocity)) {
            return false;
        }

        wheel.valid = true;
    }

    sample.valid = true;

    output = sample;

    return true;
}

void WheelEncoder::reset() {

    positionIds_.fill(-1);
    velocityIds_.fill(-1);

    positionAddresses_.fill(-1);
    velocityAddresses_.fill(-1);

    wheelRadii_.fill(0.0);

    initialized_ = false;
}
