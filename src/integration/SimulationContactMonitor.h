#pragma once

#include <mujoco/mujoco.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace f1 {

class SimulationContactMonitor {

public:

    static bool enabled() noexcept
    {
        static const bool active = []() {
            const char* value =
                std::getenv("F1_CONTACT_VALIDATION");

            return value &&
                std::strcmp(value, "1") == 0;
        }();

        return active;
    }

    void initialize(const mjModel* model) noexcept
    {
        reset();

        obstacleGeomId_ = -1;
        chassisBodyId_ = -1;

        if (!enabled() || !model) {
            return;
        }

        obstacleGeomId_ = mj_name2id(
            model,
            mjOBJ_GEOM,
            "test_static_obstacle"
        );

        chassisBodyId_ = mj_name2id(
            model,
            mjOBJ_BODY,
            "chassis"
        );

        int fixtureCount = 0;
        for (int i = 0; i < model->ngeom; ++i) {
            if (isTestObstacle(model, i)) ++fixtureCount;
        }

        std::printf(
            "[F1 CONTACT VALIDATION] "
            "obstacle_geom=%d chassis_body=%d ready=%d fixtures=%d\n",
            obstacleGeomId_,
            chassisBodyId_,
            obstacleGeomId_ >= 0 &&
            chassisBodyId_ >= 0 ? 1 : 0,
            fixtureCount
        );
    }

    void reset() noexcept
    {
        firstContactRecorded_ = false;
        previousStepTime_ = -1.0;
    }

    void observe(
        const mjModel* model,
        const mjData* data,
        double stepStart
    ) noexcept {

        if (!enabled() ||
            !model ||
            !data ||
            obstacleGeomId_ < 0 ||
            chassisBodyId_ < 0 ||
            !std::isfinite(stepStart) ||
            !std::isfinite(data->time)) {

            return;
        }

        // Handle simulation rewind.
        if (stepStart < previousStepTime_) {
            reset();
        }

        previousStepTime_ = stepStart;

        if (firstContactRecorded_) {
            return;
        }

        for (int i = 0; i < data->ncon; ++i) {

            const mjContact& contact =
                data->contact[i];

            const int geomA = contact.geom[0];
            const int geomB = contact.geom[1];

            int vehicleGeom = -1;

            int contactObstacle = -1;
            if (isTestObstacle(model, geomA)) {

                vehicleGeom = geomB;
                contactObstacle = geomA;

            } else if (isTestObstacle(model, geomB)) {

                vehicleGeom = geomA;
                contactObstacle = geomB;

            } else {

                continue;
            }

            if (!belongsToVehicle(
                    model,
                    vehicleGeom)) {

                continue;
            }

            // Require an active contact constraint
            // and geometric contact or penetration.

            if (contact.efc_address < 0 ||
                !std::isfinite(contact.dist) ||
                contact.dist > 0.0) {

                continue;
            }

            const char* vehicleGeomName =
                mj_id2name(
                    model,
                    mjOBJ_GEOM,
                    vehicleGeom
                );

            firstContactRecorded_ = true;

            obstacleGeomId_ = contactObstacle;
            publishGroundTruthBox(model, data);
            const char* obstacleName = mj_id2name(model, mjOBJ_GEOM, contactObstacle);

            std::printf(
                "[F1 GROUND TRUTH CONTACT] "
                "obstacle=%s "
                "vehicle_geom=%s "
                "step_start=%.6f "
                "step_end=%.6f "
                "step_resolution_ms=%.3f "
                "distance=%.6f "
                "position=(%.6f,%.6f,%.6f)\n",

                obstacleName ? obstacleName : "unnamed",
                vehicleGeomName
                    ? vehicleGeomName
                    : "unnamed",

                stepStart,

                static_cast<double>(data->time),

                (data->time - stepStart) * 1000.0,

                static_cast<double>(contact.dist),

                static_cast<double>(contact.pos[0]),
                static_cast<double>(contact.pos[1]),
                static_cast<double>(contact.pos[2])
            );

            break;
        }
    }

private:
    static bool isTestObstacle(const mjModel* model, int id) noexcept {
        if (id < 0 || id >= model->ngeom) return false;
        const char* name = mj_id2name(model, mjOBJ_GEOM, id);
        return name && (std::strcmp(name, "test_static_obstacle") == 0 ||
                        std::strcmp(name, "test_static_obstacle_2") == 0 ||
                        std::strcmp(name, "test_static_obstacle_3") == 0 ||
                        std::strcmp(name, "test_static_obstacle_4") == 0);
    }

    void publishGroundTruthBox(
        const mjModel* model,
        const mjData* data
    ) const noexcept {

        if (obstacleGeomId_ < 0 ||
            obstacleGeomId_ >= model->ngeom ||
            model->geom_type[obstacleGeomId_] !=
                mjGEOM_BOX) {

            return;
        }

        const mjtNum* position =
            data->geom_xpos + 3 * obstacleGeomId_;

        const mjtNum* rotation =
            data->geom_xmat + 9 * obstacleGeomId_;

        const mjtNum* size =
            model->geom_size + 3 * obstacleGeomId_;

        double extent[3]{};

        bool axisAligned = true;

        for (int row = 0; row < 3; ++row) {

            for (int col = 0; col < 3; ++col) {

                extent[row] +=
                    std::abs(rotation[row * 3 + col]) *
                    size[col];

                const double expected =
                    row == col ? 1.0 : 0.0;

                if (std::abs(
                        std::abs(rotation[row * 3 + col]) -
                        expected
                    ) > 1e-6) {

                    axisAligned = false;
                }
            }
        }

        std::printf(
            "[F1 GROUND TRUTH BOX] "
            "t=%.6f "
            "obstacle=%s "
            "center=(%.6f,%.6f,%.6f) "
            "min_x=%.6f max_x=%.6f "
            "min_y=%.6f max_y=%.6f "
            "min_z=%.6f max_z=%.6f "
            "axis_aligned=%d\n",

            static_cast<double>(data->time),
            mj_id2name(model, mjOBJ_GEOM, obstacleGeomId_),

            static_cast<double>(position[0]),
            static_cast<double>(position[1]),
            static_cast<double>(position[2]),

            position[0] - extent[0],
            position[0] + extent[0],

            position[1] - extent[1],
            position[1] + extent[1],

            position[2] - extent[2],
            position[2] + extent[2],

            axisAligned ? 1 : 0
        );
    }


    bool belongsToVehicle(
        const mjModel* model,
        int geomId
    ) const noexcept {

        if (geomId < 0 ||
            geomId >= model->ngeom) {

            return false;
        }

        int bodyId =
            model->geom_bodyid[geomId];

        while (bodyId > 0) {

            if (bodyId == chassisBodyId_) {
                return true;
            }

            bodyId = model->body_parentid[bodyId];
        }

        return false;
    }

    int obstacleGeomId_ = -1;
    int chassisBodyId_ = -1;

    bool firstContactRecorded_ = false;

    double previousStepTime_ = -1.0;
};

} // namespace f1
