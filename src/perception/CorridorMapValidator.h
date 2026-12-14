#pragma once

#include "PersistentCorridorMap.h"
#include "PointCloudConverter.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <vector>

struct ValidatedCorridorObservation
{
    GroundSurfaceVertex left{};
    GroundSurfaceVertex right{};

    double timestamp = 0.0;
    double age = 0.0;

    double heading = 0.0;
    double width = 0.0;

    float confidence = 0.0f;

    std::uint32_t observations = 0;

    bool fresh = false;
};

struct CorridorMapValidationStatistics
{
    std::size_t input = 0;

    std::size_t accepted = 0;

    std::size_t freshAccepted = 0;
    std::size_t historicalAccepted = 0;

    std::size_t expired = 0;

    std::size_t lowConfidence = 0;

    std::size_t invalidGeometry = 0;

    std::size_t outsideROI = 0;

    std::size_t contradicted = 0;

    std::size_t contradictionPoints = 0;

    double oldestAcceptedAge = 0.0;

    double processingTimeMs = 0.0;

    bool valid = false;
};

class CorridorMapValidator
{
public:

    using PointCloud =
        PointCloudConverter::PointCloud;

    static constexpr double kMaxAge = 0.35;

    static constexpr double kDecayConstant = 0.20;

    static constexpr float kMinConfidence = 0.15f;

    static constexpr double kMinX = -5.0;

    static constexpr double kMaxX = 65.0;

    static constexpr double kMaxY = 40.0;

    static constexpr double kMinObstacleHeight = 0.20;

    static constexpr double kMaxObstacleHeight = 3.0;

    static constexpr double kInteriorMargin = 0.35;

    static constexpr double kSectionHalfDepth = 1.0;

    const CorridorMapValidationStatistics&
    statistics() const
    {
        return stats_;
    }

    bool validate(

        const std::vector<CorridorMapObservation>& map,

        const BoundaryTrackingPose& pose,

        const PointCloud& nonGround,

        const GroundStatistics& ground,

        std::vector<ValidatedCorridorObservation>& output,

        std::vector<std::size_t>& rejectedIndices)
    {
        using Clock =
            std::chrono::steady_clock;

        const auto start = Clock::now();

        stats_ =
            CorridorMapValidationStatistics{};

        stats_.input = map.size();

        output.clear();

        rejectedIndices.clear();

        const auto finish = [&]() {

            stats_.accepted = output.size();

            stats_.valid =
                output.size() >= 2;

            stats_.processingTimeMs =
                std::chrono::duration<
                    double, std::milli
                >(
                    Clock::now() - start
                ).count();

            return stats_.valid;
        };

        // ==================================
        // 1. Validate acquisition context
        // ==================================

        if (!validPose(pose) ||

            !ground.groundDetected ||

            !std::isfinite(ground.planeA) ||

            !std::isfinite(ground.planeB) ||

            !std::isfinite(ground.planeC) ||

            !std::isfinite(ground.planeD) ||

            std::abs(ground.planeC) < 1e-6) {

            return finish();
        }

        // ==================================
        // 2. Collect current obstacle points
        // ==================================

        struct ObstaclePoint
        {
            double x;
            double y;
        };

        std::vector<ObstaclePoint> obstacles;

        obstacles.reserve(nonGround.size());

        for (const auto& point : nonGround) {

            if (!std::isfinite(point.x) ||

                !std::isfinite(point.y) ||

                !std::isfinite(point.z)) {

                continue;
            }

            const double groundZ = -(

                ground.planeA * point.x +

                ground.planeB * point.y +

                ground.planeD

            ) / ground.planeC;

            const double height =
                point.z - groundZ;

            if (height < kMinObstacleHeight ||

                height > kMaxObstacleHeight) {

                continue;
            }

            obstacles.push_back({

                point.x,

                point.y
            });
        }

        output.reserve(map.size());

        // ==================================
        // 3. Validate every map observation
        // ==================================

        for (std::size_t i = 0;

             i < map.size();

             ++i) {

            const auto& observation =
                map[i];

            const double age =

                pose.timestamp -

                observation.timestamp;

            if (!std::isfinite(age) ||

                age < -1e-9 ||

                age > kMaxAge) {

                ++stats_.expired;

                continue;
            }

            if (!std::isfinite(
                    observation.confidence
                )) {

                ++stats_.invalidGeometry;

                continue;
            }

            // Calculate effective confidence
            // without modifying stored confidence.

            const double effectiveConfidence =

                std::clamp(

                    static_cast<double>(
                        observation.confidence
                    ),

                    0.0,

                    1.0

                ) *

                std::exp(

                    -std::max(0.0, age) /

                    kDecayConstant
                );

            if (effectiveConfidence <
                kMinConfidence) {

                ++stats_.lowConfidence;

                continue;
            }

            ValidatedCorridorObservation local;

            local.left =
                toLocal(
                    observation.left,
                    pose
                );

            local.right =
                toLocal(
                    observation.right,
                    pose
                );

            if (!finiteVertex(local.left) ||

                !finiteVertex(local.right)) {

                ++stats_.invalidGeometry;

                continue;
            }

            local.age =
                std::max(0.0, age);

            local.timestamp =
                observation.timestamp;

            local.fresh =
                local.age <= 1e-9;

            local.observations =
                observation.observations;

            local.confidence =
                static_cast<float>(
                    effectiveConfidence
                );

            local.left.confidence =
                local.confidence;

            local.right.confidence =
                local.confidence;

            // ==============================
            // 4. Region-of-interest filtering
            // ==============================

            const double cx =
                0.5 * (

                    local.left.x +

                    local.right.x
                );

            const double cy =
                0.5 * (

                    local.left.y +

                    local.right.y
                );

            if (cx < kMinX ||

                cx > kMaxX ||

                std::abs(cy) > kMaxY) {

                ++stats_.outsideROI;

                continue;
            }

            // ==============================
            // 5. Validate section geometry
            // ==============================

            const double nx =

                local.left.x -

                local.right.x;

            const double ny =

                local.left.y -

                local.right.y;

            local.width =
                std::hypot(nx, ny);

            if (local.width < 3.0 ||

                local.width > 40.0) {

                ++stats_.invalidGeometry;

                continue;
            }

            local.heading =
                std::atan2(-nx, ny);

            const double normalX =
                nx / local.width;

            const double normalY =
                ny / local.width;

            const double forwardX =
                normalY;

            const double forwardY =
                -normalX;

            // ==============================
            // 6. Contradiction detection
            // ==============================

            const double interiorHalfWidth =

                0.5 * local.width -

                kInteriorMargin;

            std::size_t contradictions = 0;

            for (const auto& point :
                 obstacles) {

                const double dx =
                    point.x - cx;

                const double dy =
                    point.y - cy;

                const double longitudinal =

                    dx * forwardX +

                    dy * forwardY;

                if (std::abs(longitudinal) >
                    kSectionHalfDepth) {

                    continue;
                }

                const double lateral =

                    dx * normalX +

                    dy * normalY;

                if (std::abs(lateral) >=
                    interiorHalfWidth) {

                    continue;
                }

                ++contradictions;
            }

            if (contradictions > 0) {

                ++stats_.contradicted;

                stats_.contradictionPoints +=
                    contradictions;

                // Record the original map index
                // for permanent removal.

                rejectedIndices.push_back(i);

                continue;
            }

            // ==============================
            // 7. Reproject onto current ground
            // ==============================

            local.left.z =
                projectGround(
                    local.left,
                    ground
                );

            local.right.z =
                projectGround(
                    local.right,
                    ground
                );

            if (!finiteVertex(local.left) ||

                !finiteVertex(local.right)) {

                ++stats_.invalidGeometry;

                continue;
            }

            // ==============================
            // 8. Accept validated observation
            // ==============================

            output.push_back(local);

            if (local.fresh) {

                ++stats_.freshAccepted;

            } else {

                ++stats_.historicalAccepted;
            }

            stats_.oldestAcceptedAge =
                std::max(

                    stats_.oldestAcceptedAge,

                    local.age
                );
        }

        return finish();
    }

private:

    CorridorMapValidationStatistics stats_;

    static bool finiteVertex(
        const GroundSurfaceVertex& vertex)
    {
        return

            std::isfinite(vertex.x) &&

            std::isfinite(vertex.y) &&

            std::isfinite(vertex.z) &&

            std::isfinite(vertex.confidence);
    }

    static bool validPose(
        const BoundaryTrackingPose& pose)
    {
        if (!pose.valid ||

            !std::isfinite(pose.timestamp)) {

            return false;
        }

        for (double value : pose.position) {

            if (!std::isfinite(value)) {

                return false;
            }
        }

        for (double value : pose.rotation) {

            if (!std::isfinite(value)) {

                return false;
            }
        }

        return true;
    }

    static GroundSurfaceVertex toLocal(

        const GroundSurfaceVertex& vertex,

        const BoundaryTrackingPose& pose)
    {
        GroundSurfaceVertex result = vertex;

        const double dx =
            vertex.x - pose.position[0];

        const double dy =
            vertex.y - pose.position[1];

        const double dz =
            vertex.z - pose.position[2];

        const auto& r =
            pose.rotation;

        result.x = static_cast<float>(

            r[0] * dx +

            r[3] * dy +

            r[6] * dz
        );

        result.y = static_cast<float>(

            r[1] * dx +

            r[4] * dy +

            r[7] * dz
        );

        result.z = static_cast<float>(

            r[2] * dx +

            r[5] * dy +

            r[8] * dz
        );

        return result;
    }

    static float projectGround(

        const GroundSurfaceVertex& vertex,

        const GroundStatistics& ground)
    {
        return static_cast<float>(-(

            ground.planeA * vertex.x +

            ground.planeB * vertex.y +

            ground.planeD

        ) / ground.planeC);
    }
};
