#pragma once

#include "LocalAvoidanceTrajectory.h"
#include "../geometry/PredictiveCollisionChecker.h"
#include "../geometry/PredictiveClearanceChecker.h"
#include "../geometry/PredictiveCorridorChecker.h"
#include "../geometry/MultiSourceCorridorChecker.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstddef>
#include <limits>

namespace f1 {

enum class LocalAvoidanceValidationStatus {

    InvalidInput,
    UnknownObstacleGeometry,
    CollisionDetected,
    InsufficientClearance,
    UnknownCorridorGeometry,
    CorridorRejected,
    GeometricallyValid,
    RollingPrefixValid
};

// Candidate lookahead may include a hypothetical straight continuation.
enum class AvoidanceValidationExtent {
    ExtendedLookahead,
    ActualPath
};

inline const char* avoidanceValidationStatusName(
    LocalAvoidanceValidationStatus status) noexcept {
    switch (status) {
        case LocalAvoidanceValidationStatus::InvalidInput: return "INVALID_INPUT";
        case LocalAvoidanceValidationStatus::UnknownObstacleGeometry: return "UNKNOWN_OBSTACLES";
        case LocalAvoidanceValidationStatus::CollisionDetected: return "COLLISION";
        case LocalAvoidanceValidationStatus::InsufficientClearance: return "CLEARANCE";
        case LocalAvoidanceValidationStatus::UnknownCorridorGeometry: return "UNKNOWN_CORRIDOR";
        case LocalAvoidanceValidationStatus::CorridorRejected: return "CORRIDOR";
        case LocalAvoidanceValidationStatus::GeometricallyValid: return "VALID";
        case LocalAvoidanceValidationStatus::RollingPrefixValid: return "PREFIX_VALID";
    }
    return "UNKNOWN";
}

struct LocalAvoidanceValidationResult {

    LocalAvoidanceValidationStatus status =
        LocalAvoidanceValidationStatus::InvalidInput;

    double minimumClearance =
        std::numeric_limits<double>::infinity();

    double interpolationMargin = 0.0;
    double validatedCorridorDistance = 0.0;
    bool corridorFullyValidated = false;

    std::size_t trajectoryPoints = 0;
    std::size_t checkedSegments = 0;

    std::size_t obstacleChunks = 0;
    std::size_t corridorChunks = 0;

    std::size_t rejectedChunkStart =
        std::numeric_limits<std::size_t>::max();

    std::uint32_t rejectedObstacleId = 0;
    std::size_t rejectedObstacleIndex =
        std::numeric_limits<std::size_t>::max();
    bool valid = false;
};

class LocalAvoidanceValidator {

private:

    static MPCPredictionSnapshot makeChunk(

        const LocalAvoidanceTrajectory& trajectory,
        std::size_t start,
        std::size_t count,
        double simulationTime

    ) noexcept {

        MPCPredictionSnapshot snapshot{};

        snapshot.timestamp = simulationTime;

        // Synthetic time coordinates for geometry only.
        // These are NOT physical arrival times or TTC.
        snapshot.dt = 0.1;

        snapshot.sequence = 1 + start;
        snapshot.stateCount = count;
        snapshot.valid = true;

        for (std::size_t i = 0; i < count; ++i) {

            const auto& point =
                trajectory.points[start + i];

            auto& state = snapshot.states[i];

            state.time =
                static_cast<double>(i) * snapshot.dt;

            state.x = point.x;
            state.y = point.y;
            state.heading = point.heading;
        }

        return snapshot;
    }

public:

    static LocalAvoidanceValidationResult evaluate(

        const AvoidancePathRequest& request,

        const WorldObstacleSnapshot& obstacles,

        const WorldCorridorSnapshot& corridor,

        double simulationTime,

        double requiredClearance = 0.50,

        VehicleFootprintDimensions dimensions = {},
        std::size_t firstPoint = 0,
        double corridorLookaheadDistance =
            std::numeric_limits<double>::infinity(),
        const WorldCorridorSnapshot* alternateCorridor = nullptr,
        AvoidanceValidationExtent extent =
            AvoidanceValidationExtent::ExtendedLookahead

    ) noexcept {

        LocalAvoidanceValidationResult result{};

        if (!request.isValid() ||
            !dimensions.isValid() ||
            !std::isfinite(simulationTime) ||
            !std::isfinite(requiredClearance) ||
            requiredClearance < 0.0 ||
            !(corridorLookaheadDistance > 0.0)) {

            return result;
        }

        auto trajectory =
            LocalAvoidanceTrajectoryGenerator::generate(
                request
            );

        if (!trajectory.valid ||
            trajectory.pointCount < 2 ||
            firstPoint >= trajectory.pointCount - 1) {

            return result;
        }

        result.trajectoryPoints =
            trajectory.pointCount;

        const std::size_t originalPointCount =
            trajectory.pointCount;

        std::size_t corridorEnd =
            trajectory.pointCount - 1;

        if (std::isfinite(corridorLookaheadDistance)) {

            const double targetProgress =
                trajectory.points[firstPoint].arcLength +
                corridorLookaheadDistance;

            // Extend the requested occupancy check near
            // the endpoint. Do not extend the road mesh.

            while (
                extent == AvoidanceValidationExtent::ExtendedLookahead &&
                trajectory.points[
                    trajectory.pointCount - 1
                ].arcLength < targetProgress - 1e-9
            ) {

                if (trajectory.pointCount >=
                    trajectory.points.size()) {
                    return result;
                }

                auto point = trajectory.points[
                    trajectory.pointCount - 1
                ];

                const double step = std::min(
                    request.sampleSpacing,
                    targetProgress - point.arcLength
                );

                if (step <= 1e-9) break;

                point.x += step * std::cos(point.heading);
                point.y += step * std::sin(point.heading);

                point.arcLength += step;
                point.forwardProgress += step;

                point.curvature = 0.0;
                point.steering = 0.0;

                trajectory.points[
                    trajectory.pointCount++
                ] = point;
            }

            corridorEnd = trajectory.pointCount - 1;

            while (
                corridorEnd > firstPoint + 1 &&
                trajectory.points[
                    corridorEnd - 1
                ].arcLength >= targetProgress
            ) {
                --corridorEnd;
            }
        }

        // Bound deviation between the continuous quintic
        // and the linearly interpolated sampled poses.

        const double transitionLength = std::min(
            request.entryLength,
            request.returnLength
        );

        const double secondDerivativeBound =
            5.773502691896258 *
            std::abs(request.lateralOffset) /
            (transitionLength * transitionLength);

        const double ds = request.sampleSpacing;

        const double positionError =
            secondDerivativeBound * ds * ds / 8.0;

        const double headingError =
            secondDerivativeBound * ds;

        const double radius = std::hypot(
            std::max(dimensions.front, dimensions.rear),
            std::max(dimensions.left, dimensions.right)
        );

        const double margin =
            positionError + radius * headingError;

        if (!std::isfinite(margin)) {
            return result;
        }

        result.interpolationMargin = margin;

        // Conservative occupancy inflation.

        dimensions.front += margin;
        dimensions.rear += margin;
        dimensions.left += margin;
        dimensions.right += margin;

        if (!obstacles.isCompleteAndFresh(simulationTime)) {

            result.status =
                LocalAvoidanceValidationStatus::
                    UnknownObstacleGeometry;

            return result;
        }

        constexpr std::size_t capacity =
            MPCPredictionSnapshot::kMaxHorizon + 1;

        PredictiveCollisionChecker collisionChecker;
        PredictiveClearanceChecker clearanceChecker;
        PredictiveCorridorChecker corridorChecker;

        // Validate obstacle occupancy over the entire path.

        for (std::size_t start = firstPoint;
             start + 1 < trajectory.pointCount;) {

            const std::size_t count = std::min(
                capacity,
                trajectory.pointCount - start
            );

            const auto snapshot = makeChunk(
                trajectory,
                start,
                count,
                simulationTime
            );

            MPCFootprintPrediction occupancy;

            if (!occupancy.build(
                    snapshot,
                    simulationTime,
                    dimensions)) {

                return result;
            }

            ++result.obstacleChunks;

            result.checkedSegments += count - 1;

            const auto collision =
                collisionChecker.evaluate(
                    occupancy,
                    obstacles,
                    simulationTime
                );

            if (collision.hasCollision()) {

                result.status =
                    LocalAvoidanceValidationStatus::
                        CollisionDetected;

                result.minimumClearance = 0.0;
                result.rejectedObstacleId = collision.firstObstacleId;
                result.rejectedObstacleIndex = collision.firstObstacleIndex;
                result.rejectedChunkStart = start;

                return result;
            }

            if (!collision.valid ||
                !collision.complete ||
                collision.status !=
                    PredictiveCollisionStatus::
                        NoDetectedOverlap) {

                result.status =
                    LocalAvoidanceValidationStatus::
                        UnknownObstacleGeometry;

                result.rejectedChunkStart = start;

                return result;
            }

            const auto clearance =
                clearanceChecker.evaluate(
                    occupancy,
                    obstacles,
                    simulationTime
                );

            if (!clearance.valid ||
                (obstacles.obstacleCount > 0 &&
                 !clearance.minimumClearance.available)) {

                result.status =
                    LocalAvoidanceValidationStatus::
                        UnknownObstacleGeometry;

                result.rejectedChunkStart = start;

                return result;
            }

            if (clearance.minimumClearance.available) {

                const double distance =
                    clearance.minimumClearance.distance;

                if (!std::isfinite(distance) ||
                    distance < 0.0) {

                    result.status =
                        LocalAvoidanceValidationStatus::
                            UnknownObstacleGeometry;

                    result.rejectedChunkStart = start;

                    return result;
                }

                result.minimumClearance = std::min(
                    result.minimumClearance,
                    distance
                );

                if (distance < requiredClearance) {

                    result.rejectedObstacleId = clearance.minimumClearance.obstacleId;
                    result.rejectedObstacleIndex = clearance.minimumClearance.obstacleIndex;

                    result.status =
                        LocalAvoidanceValidationStatus::
                            InsufficientClearance;

                    result.rejectedChunkStart = start;

                    return result;
                }
            }

            // Preserve a shared endpoint between chunks.
            start += count - 1;
        }

        // Obstacle and corridor data must describe
        // the same synchronized perception scan.

        if (!corridor.complete ||
            !corridor.isFresh(simulationTime) ||
            corridor.scanSequence != obstacles.scanSequence ||
            std::abs(
                corridor.timestamp - obstacles.timestamp
            ) > 1e-9) {

            result.status =
                LocalAvoidanceValidationStatus::
                    UnknownCorridorGeometry;

            return result;
        }

        // Validate the observed corridor window.

        for (std::size_t start = firstPoint;
             start < corridorEnd;) {

            const std::size_t count = std::min(
                capacity,
                corridorEnd - start + 1
            );

            const auto snapshot = makeChunk(
                trajectory,
                start,
                count,
                simulationTime
            );

            const auto containment =
                corridorChecker.evaluate(
                    snapshot,
                    corridor,
                    simulationTime,
                    dimensions
                );

            ++result.corridorChunks;

            if (!MultiSourceCorridorChecker::fullyContained(
                    containment
                ) &&

                !MultiSourceCorridorChecker::covers(
                    snapshot,
                    corridor,
                    alternateCorridor,
                    simulationTime,
                    dimensions
                )) {

                std::printf(
                    "[F1 AVOIDANCE CORRIDOR REJECT] "
                    "t=%.3f chunk_start=%zu "
                    "status=%d initial_coverage=%.4f "
                    "minimum_coverage=%.4f "
                    "first_incomplete=%zu "
                    "valid=%d complete=%d\n",
                    simulationTime,
                    start,
                    static_cast<int>(containment.status),
                    containment.initialCoverageRatio,
                    containment.minimumCoverageRatio,
                    containment.firstIncompleteSegment,
                    static_cast<int>(containment.valid),
                    static_cast<int>(containment.complete)
                );

                result.status =
                    LocalAvoidanceValidationStatus::
                        CorridorRejected;

                result.rejectedChunkStart = start;

                return result;
            }

            start += count - 1;
        }

        result.validatedCorridorDistance =
            trajectory.points[corridorEnd].arcLength -
            trajectory.points[firstPoint].arcLength;

        result.corridorFullyValidated =
            corridorEnd >= originalPointCount - 1;

        result.status = result.corridorFullyValidated

            ? LocalAvoidanceValidationStatus::
                GeometricallyValid

            : LocalAvoidanceValidationStatus::
                RollingPrefixValid;

        result.valid = true;

        return result;
    }
};

}  // namespace f1
