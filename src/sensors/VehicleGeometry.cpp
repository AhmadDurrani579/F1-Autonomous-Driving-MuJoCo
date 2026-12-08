#include "VehicleGeometry.h"

#include <array>
#include <cmath>

namespace {

constexpr std::array<const char*, 4> bodyNames{
    "FL_wheel",
    "FR_wheel",
    "RL_wheel",
    "RR_wheel"
};

constexpr std::array<const char*, 4> jointNames{
    "spin_FL",
    "spin_FR",
    "spin_RL",
    "spin_RR"
};

constexpr std::array<const char*, 4> collisionNames{
    "FL_collision",
    "FR_collision",
    "RL_collision",
    "RR_collision"
};


// Transform a body origin into the chassis frame
// using the model's reference body transformations.

bool resolveBodyPosition(
    const mjModel* model,
    int bodyId,
    int chassisId,
    Vector3& output)
{
    mjtNum position[3] = {
        0.0, 0.0, 0.0
    };

    int currentBody = bodyId;

    while (currentBody != chassisId) {

        if (currentBody <= 0 ||
            currentBody >= model->nbody) {

            return false;
        }

        const mjtNum* translation =
            model->body_pos + 3 * currentBody;

        const mjtNum* quaternion =
            model->body_quat + 4 * currentBody;

        mjtNum rotated[3];

        mju_rotVecQuat(
            rotated,
            position,
            quaternion
        );

        for (int i = 0; i < 3; ++i) {

            position[i] =
                rotated[i] + translation[i];
        }

        const int parent =
            model->body_parentid[currentBody];

        if (parent >= currentBody) {
            return false;
        }

        currentBody = parent;
    }

    output.x = position[0];
    output.y = position[1];
    output.z = position[2];

    return
        std::isfinite(output.x) &&
        std::isfinite(output.y) &&
        std::isfinite(output.z);
}


// Extract the nominal radius from the supported
// wheel collision geometry.

bool resolveWheelRadius(
    const mjModel* model,
    int geomId,
    double& radius)
{
    if (geomId < 0 ||
        geomId >= model->ngeom) {

        return false;
    }

    const int type =
        model->geom_type[geomId];

    const mjtNum* size =
        model->geom_size + 3 * geomId;

    switch (type) {

        case mjGEOM_CYLINDER:

            radius = size[0];
            break;

        case mjGEOM_ELLIPSOID:

            // Our front tyres have equal radial
            // semi-axes in the geom X-Y plane.

            if (std::abs(size[0] - size[1]) >
                    1e-6) {

                return false;
            }

            radius = size[0];
            break;

        case mjGEOM_SPHERE:

            radius = size[0];
            break;

        default:

            return false;
    }

    return std::isfinite(radius) &&
           radius > 0.0;
}

}  // namespace


bool VehicleGeometry::initialize(
    const mjModel* model)
{
    reset();

    if (model == nullptr) {
        return false;
    }

    chassisBodyId_ = mj_name2id(
        model,
        mjOBJ_BODY,
        "chassis"
    );

    if (chassisBodyId_ <= 0) {

        reset();
        return false;
    }

    for (std::size_t i = 0;
         i < WheelCount;
         ++i) {

        auto& wheel = wheels_[i];

        // Resolve model object IDs.

        wheel.bodyId = mj_name2id(
            model,
            mjOBJ_BODY,
            bodyNames[i]
        );

        wheel.jointId = mj_name2id(
            model,
            mjOBJ_JOINT,
            jointNames[i]
        );

        wheel.collisionGeomId = mj_name2id(
            model,
            mjOBJ_GEOM,
            collisionNames[i]
        );

        if (wheel.bodyId <= 0 ||
            wheel.jointId < 0 ||
            wheel.collisionGeomId < 0) {

            reset();
            return false;
        }

        // Validate the wheel rotation joint.

        if (model->jnt_type[wheel.jointId] !=
                mjJNT_HINGE ||

            model->jnt_bodyid[wheel.jointId] !=
                wheel.bodyId) {

            reset();
            return false;
        }

        // Validate collision geom ownership.

        if (model->geom_bodyid[
                wheel.collisionGeomId] !=
                    wheel.bodyId) {

            reset();
            return false;
        }

        // Extract nominal wheel centre position.

        if (!resolveBodyPosition(
                model,
                wheel.bodyId,
                chassisBodyId_,
                wheel.position)) {

            reset();
            return false;
        }

        // Extract nominal tyre radius.

        if (!resolveWheelRadius(
                model,
                wheel.collisionGeomId,
                wheel.radius)) {

            reset();
            return false;
        }

        wheel.valid = true;
    }

    // Calculate the axle centre positions.

    const double frontAxleX =
        (
            wheels_[0].position.x +
            wheels_[1].position.x
        ) / 2.0;

    const double rearAxleX =
        (
            wheels_[2].position.x +
            wheels_[3].position.x
        ) / 2.0;

    wheelbase_ =
        frontAxleX - rearAxleX;

    frontTrackWidth_ =
        wheels_[0].position.y -
        wheels_[1].position.y;

    rearTrackWidth_ =
        wheels_[2].position.y -
        wheels_[3].position.y;

    if (!std::isfinite(wheelbase_) ||
        !std::isfinite(frontTrackWidth_) ||
        !std::isfinite(rearTrackWidth_) ||
        wheelbase_ <= 0.0 ||
        frontTrackWidth_ <= 0.0 ||
        rearTrackWidth_ <= 0.0) {

        reset();
        return false;
    }

    initialized_ = true;

    return true;
}


void VehicleGeometry::reset()
{
    wheels_.fill(WheelGeometry{});

    chassisBodyId_ = -1;

    wheelbase_ = 0.0;

    frontTrackWidth_ = 0.0;

    rearTrackWidth_ = 0.0;

    initialized_ = false;
}
