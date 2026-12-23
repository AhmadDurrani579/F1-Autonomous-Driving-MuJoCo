#pragma once

#include "../controllers/MPCPredictionSnapshot.h"
#include "../geometry/MPCFootprintPrediction.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace f1 {

struct CameraProjectionPose
{
    std::array<double, 3> position{};

    // MuJoCo camera-to-world rotation matrix.
    // Row-major storage.
    std::array<double, 9> rotation{};

    double verticalFovDeg = 45.0;

    int width = 1920;
    int height = 1080;

    bool valid = false;
};

struct CameraImagePoint
{
    // Normalized image coordinates.
    // Top-left: (0, 0)
    // Bottom-right: (1, 1)

    double u = 0.0;
    double v = 0.0;
};

struct CameraTrajectorySegment
{
    CameraImagePoint start{};
    CameraImagePoint end{};
};

struct CameraTrajectoryProjection
{
    static constexpr std::size_t kCapacity =
        MPCPredictionSnapshot::kMaxHorizon;

    std::array<
        CameraTrajectorySegment,
        kCapacity
    > left{};

    std::array<
        CameraTrajectorySegment,
        kCapacity
    > right{};

    std::size_t leftCount = 0;
    std::size_t rightCount = 0;

    std::uint64_t predictionSequence = 0;

    double predictionTimestamp = 0.0;
    double cameraTimestamp = 0.0;

    bool valid = false;
};

class CameraTrajectoryProjector
{
private:

    struct CameraPoint
    {
        double x = 0.0;
        double y = 0.0;
        double depth = 0.0;
    };

public:

    static bool project(
        const MPCPredictionSnapshot& prediction,
        const CameraProjectionPose& camera,
        double simulationTime,
        CameraTrajectoryProjection& result,
        double groundZ = 0.0,
        VehicleFootprintDimensions dimensions = {}
    ) noexcept
    {
        result = {};

        if (!camera.valid ||
            !prediction.isFresh(simulationTime) ||
            !dimensions.isValid() ||
            !std::isfinite(groundZ) ||
            prediction.stateCount < 2 ||
            prediction.stateCount >
                prediction.states.size() ||
            camera.width <= 0 ||
            camera.height <= 0 ||
            !std::isfinite(camera.verticalFovDeg) ||
            camera.verticalFovDeg <= 0.0 ||
            camera.verticalFovDeg >= 180.0) {

            return false;
        }

        for (double value : camera.position) {

            if (!std::isfinite(value)) {

                return false;
            }
        }

        for (double value : camera.rotation) {

            if (!std::isfinite(value)) {

                return false;
            }
        }

        constexpr double pi =
            3.14159265358979323846;

        const double tanY = std::tan(
            camera.verticalFovDeg *
            pi / 360.0
        );

        const double aspect =
            static_cast<double>(camera.width) /
            static_cast<double>(camera.height);

        const double tanX = tanY * aspect;

        if (!std::isfinite(tanX) ||
            !std::isfinite(tanY) ||
            tanX <= 0.0 ||
            tanY <= 0.0) {

            return false;
        }

        const VehicleFootprintGenerator generator(
            dimensions
        );

        VehicleFootprint previous{};

        for (std::size_t i = 0;
             i < prediction.stateCount;
             ++i) {

            const auto& state =
                prediction.states[i];

            const auto footprint =
                generator.generate(
                    state.x,
                    state.y,
                    state.heading,
                    state.time
                );

            if (!footprint.valid) {

                result = {};
                return false;
            }

            if (i > 0) {

                CameraTrajectorySegment segment{};

                // Front-left corner trajectory.

                if (projectSegment(
                        previous.corners[0],
                        footprint.corners[0],
                        groundZ,
                        camera,
                        tanX,
                        tanY,
                        segment)) {

                    result.left[
                        result.leftCount++
                    ] = segment;
                }

                // Front-right corner trajectory.

                if (projectSegment(
                        previous.corners[3],
                        footprint.corners[3],
                        groundZ,
                        camera,
                        tanX,
                        tanY,
                        segment)) {

                    result.right[
                        result.rightCount++
                    ] = segment;
                }
            }

            previous = footprint;
        }

        result.predictionSequence =
            prediction.sequence;

        result.predictionTimestamp =
            prediction.timestamp;

        result.cameraTimestamp =
            simulationTime;

        result.valid =
            result.leftCount > 0 ||
            result.rightCount > 0;

        return result.valid;
    }

private:

    // ========================================================
    // World coordinates to camera coordinates
    // ========================================================

    static CameraPoint worldToCamera(
        const FootprintPoint& point,
        double groundZ,
        const CameraProjectionPose& camera
    ) noexcept
    {
        const double dx =
            point.x - camera.position[0];

        const double dy =
            point.y - camera.position[1];

        const double dz =
            groundZ - camera.position[2];

        const auto& r = camera.rotation;

        CameraPoint result{};

        result.x =
            r[0] * dx +
            r[3] * dy +
            r[6] * dz;

        result.y =
            r[1] * dx +
            r[4] * dy +
            r[7] * dz;

        // MuJoCo cameras look along local negative Z.

        result.depth = -(
            r[2] * dx +
            r[5] * dy +
            r[8] * dz
        );

        return result;
    }

    // ========================================================
    // Segment clipping
    // ========================================================

    static bool clipPlane(
        double a,
        double b,
        double& start,
        double& end
    ) noexcept
    {
        if (!std::isfinite(a) ||
            !std::isfinite(b)) {

            return false;
        }

        if (a < 0.0 && b < 0.0) {

            return false;
        }

        if (a >= 0.0 && b >= 0.0) {

            return true;
        }

        const double t = a / (a - b);

        if (a < 0.0) {

            start = std::max(start, t);

        } else {

            end = std::min(end, t);
        }

        return start <= end;
    }

    static CameraPoint interpolate(
        const CameraPoint& a,
        const CameraPoint& b,
        double t
    ) noexcept
    {
        return {
            std::lerp(a.x, b.x, t),
            std::lerp(a.y, b.y, t),
            std::lerp(a.depth, b.depth, t)
        };
    }

    // ========================================================
    // Perspective projection
    // ========================================================

    static CameraImagePoint toImage(
        const CameraPoint& point,
        double tanX,
        double tanY
    ) noexcept
    {
        return {
            std::clamp(
                0.5 + point.x /
                    (2.0 * point.depth * tanX),
                0.0,
                1.0
            ),

            std::clamp(
                0.5 - point.y /
                    (2.0 * point.depth * tanY),
                0.0,
                1.0
            )
        };
    }

    static bool projectSegment(
        const FootprintPoint& worldA,
        const FootprintPoint& worldB,
        double groundZ,
        const CameraProjectionPose& camera,
        double tanX,
        double tanY,
        CameraTrajectorySegment& result
    ) noexcept
    {
        const auto a = worldToCamera(
            worldA, groundZ, camera
        );

        const auto b = worldToCamera(
            worldB, groundZ, camera
        );

        constexpr double nearDepth = 0.05;

        double start = 0.0;
        double end = 1.0;

        // Clip against the near plane and
        // four camera frustum boundaries.

        if (!clipPlane(
                a.depth - nearDepth,
                b.depth - nearDepth,
                start, end) ||

            !clipPlane(
                a.depth * tanX + a.x,
                b.depth * tanX + b.x,
                start, end) ||

            !clipPlane(
                a.depth * tanX - a.x,
                b.depth * tanX - b.x,
                start, end) ||

            !clipPlane(
                a.depth * tanY + a.y,
                b.depth * tanY + b.y,
                start, end) ||

            !clipPlane(
                a.depth * tanY - a.y,
                b.depth * tanY - b.y,
                start, end)) {

            return false;
        }

        const auto clippedA =
            interpolate(a, b, start);

        const auto clippedB =
            interpolate(a, b, end);

        if (clippedA.depth <= 0.0 ||
            clippedB.depth <= 0.0) {

            return false;
        }

        result.start =
            toImage(clippedA, tanX, tanY);

        result.end =
            toImage(clippedB, tanX, tanY);

        return
            std::isfinite(result.start.u) &&
            std::isfinite(result.start.v) &&
            std::isfinite(result.end.u) &&
            std::isfinite(result.end.v);
    }
};

} // namespace f1