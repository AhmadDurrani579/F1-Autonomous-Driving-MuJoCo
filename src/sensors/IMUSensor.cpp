#include "IMUSensor.h"

#include <cmath>

bool IMUSensor::initialize(const mjModel* model)
{
    reset();

    if (!model) {
        return false;
    }

    accelerometerId_ = mj_name2id(
        model,
        mjOBJ_SENSOR,
        "imu_accel"
    );

    gyroscopeId_ = mj_name2id(
        model,
        mjOBJ_SENSOR,
        "imu_gyro"
    );

    if (accelerometerId_ < 0 ||
        gyroscopeId_ < 0) {
        reset();
        return false;
    }

    if (model->sensor_dim[accelerometerId_] != 3 ||
        model->sensor_dim[gyroscopeId_] != 3) {
        reset();
        return false;
    }

    if (model->sensor_type[accelerometerId_] !=
            mjSENS_ACCELEROMETER ||
        model->sensor_type[gyroscopeId_] !=
            mjSENS_GYRO) {
        reset();
        return false;
    }

    accelerometerAddress_ =
        model->sensor_adr[accelerometerId_];

    gyroscopeAddress_ =
        model->sensor_adr[gyroscopeId_];

    if (accelerometerAddress_ < 0 ||
        gyroscopeAddress_ < 0 ||
        accelerometerAddress_ + 3 >
            model->nsensordata ||
        gyroscopeAddress_ + 3 >
            model->nsensordata) {
        reset();
        return false;
    }

    initialized_ = true;

    return true;
}

bool IMUSensor::read(
    const mjData* data,
    double timestamp,
    IMUData& output
) const
{
    output = IMUData{};

    if (!initialized_ || !data ||
        !std::isfinite(timestamp)) {
        return false;
    }

    output.timestamp = timestamp;

    output.linearAcceleration.x =
        data->sensordata[accelerometerAddress_];

    output.linearAcceleration.y =
        data->sensordata[accelerometerAddress_ + 1];

    output.linearAcceleration.z =
        data->sensordata[accelerometerAddress_ + 2];

    output.angularVelocity.x =
        data->sensordata[gyroscopeAddress_];

    output.angularVelocity.y =
        data->sensordata[gyroscopeAddress_ + 1];

    output.angularVelocity.z =
        data->sensordata[gyroscopeAddress_ + 2];

    const auto& a = output.linearAcceleration;
    const auto& g = output.angularVelocity;

    output.valid =
        std::isfinite(a.x) &&
        std::isfinite(a.y) &&
        std::isfinite(a.z) &&
        std::isfinite(g.x) &&
        std::isfinite(g.y) &&
        std::isfinite(g.z);

    return output.valid;
}

void IMUSensor::reset()
{
    accelerometerId_ = -1;
    gyroscopeId_ = -1;

    accelerometerAddress_ = -1;
    gyroscopeAddress_ = -1;

    initialized_ = false;
}
