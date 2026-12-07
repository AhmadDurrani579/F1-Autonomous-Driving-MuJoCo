#include "SteeringSensor.h"

#include <cmath>


namespace {


// ==========================================
// Resolve and validate MuJoCo steering sensor
// ==========================================

bool resolveSensor(
    const mjModel* model,
    const char* sensorName,
    const char* jointName,
    int& sensorId,
    int& address)
{
    if (model == nullptr) {

        return false;
    }


    // Resolve sensor ID.

    const int id =
        mj_name2id(
            model,
            mjOBJ_SENSOR,
            sensorName
        );

    if (id < 0 || id >= model->nsensor) {

        return false;
    }


    // Verify sensor type.

    if (model->sensor_type[id] !=
        mjSENS_JOINTPOS) {

        return false;
    }


    // Steering angle is a scalar measurement.

    if (model->sensor_dim[id] != 1) {

        return false;
    }


    // Verify sensor object type.

    if (model->sensor_objtype[id] !=
        mjOBJ_JOINT) {

        return false;
    }


    // Resolve expected steering joint.

    const int jointId =
        mj_name2id(
            model,
            mjOBJ_JOINT,
            jointName
        );

    if (jointId < 0 ||
        jointId >= model->njnt) {

        return false;
    }


    // Verify correct joint association.

    if (model->sensor_objid[id] != jointId) {

        return false;
    }


    // Steering joint must be a hinge.

    if (model->jnt_type[jointId] !=
        mjJNT_HINGE) {

        return false;
    }


    // Validate sensor data address.

    const int sensorAddress =
        model->sensor_adr[id];

    if (sensorAddress < 0 ||
        sensorAddress >= model->nsensordata) {

        return false;
    }


    // Apply validated references.

    sensorId = id;

    address = sensorAddress;

    return true;
}


} // namespace


// ==========================================
// Initialize steering sensors
// ==========================================

bool SteeringSensor::initialize(
    const mjModel* model)
{
    reset();

    if (model == nullptr) {

        return false;
    }


    // ======================================
    // Front-left steering sensor
    // ======================================

    const bool frontLeftValid =
        resolveSensor(
            model,
            "steering_fl_pos",
            "steer_FL",
            frontLeftSensorId_,
            frontLeftAddress_
        );


    // ======================================
    // Front-right steering sensor
    // ======================================

    const bool frontRightValid =
        resolveSensor(
            model,
            "steering_fr_pos",
            "steer_FR",
            frontRightSensorId_,
            frontRightAddress_
        );


    // Both sensors must be available.

    if (!frontLeftValid ||
        !frontRightValid ||
        frontLeftAddress_ == frontRightAddress_) {

        reset();

        return false;
    }


    initialized_ = true;

    return true;
}


// ==========================================
// Read steering angle measurements
// ==========================================

SteeringData SteeringSensor::read(
    const mjData* data,
    double timestamp)
{
    SteeringData measurement;

    measurement.timestamp = timestamp;

    measurement.sequence = sampleCount_;


    // ======================================
    // Validate sensor lifecycle
    // ======================================

    if (!initialized_ ||
        data == nullptr ||
        data->sensordata == nullptr) {

        return measurement;
    }


    // ======================================
    // Validate timestamp
    // ======================================

    if (!std::isfinite(timestamp) ||
        timestamp < 0.0) {

        return measurement;
    }


    // ======================================
    // Read actual front steering angles
    // ======================================

    const double frontLeftAngle =
        data->sensordata[frontLeftAddress_];

    const double frontRightAngle =
        data->sensordata[frontRightAddress_];


    // ======================================
    // Validate measurements
    // ======================================

    if (!std::isfinite(frontLeftAngle) ||
        !std::isfinite(frontRightAngle)) {

        return measurement;
    }


    // ======================================
    // Construct valid steering sample
    // ======================================

    measurement.frontLeftAngle =
        frontLeftAngle;

    measurement.frontRightAngle =
        frontRightAngle;

    measurement.sequence =
        ++sampleCount_;

    measurement.valid = true;

    return measurement;
}


// ==========================================
// Reset steering sensor
// ==========================================

void SteeringSensor::reset()
{
    frontLeftSensorId_ = -1;

    frontRightSensorId_ = -1;

    frontLeftAddress_ = -1;

    frontRightAddress_ = -1;

    sampleCount_ = 0;

    initialized_ = false;
}
