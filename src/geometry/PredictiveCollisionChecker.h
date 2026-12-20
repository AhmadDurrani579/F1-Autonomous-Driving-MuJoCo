#pragma once

#include "ConvexPolygonCollision.h"
#include "MPCFootprintPrediction.h"
#include "WorldObstacleSnapshot.h"

#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace f1 {

enum class PredictiveCollisionStatus {

    Unknown,
    NoDetectedOverlap,
    PredictedCollision,
    CurrentOverlap
};

struct PredictiveCollisionResult {

    static constexpr std::size_t kInvalidIndex =
        std::numeric_limits<std::size_t>::max();

    PredictiveCollisionStatus status =
        PredictiveCollisionStatus::Unknown;

    std::uint64_t predictionSequence = 0;
    std::uint64_t obstacleScanSequence = 0;

    double predictionTimestamp = 0.0;
    double obstacleTimestamp = 0.0;

    double assessmentTimestamp = 0.0;

    double predictionAge = 0.0;
    double obstacleAge = 0.0;

    std::size_t obstacleCount = 0;

    std::size_t footprintChecks = 0;
    std::size_t sweptChecks = 0;

    std::size_t broadPhaseRejections = 0;
    std::size_t satAxesTested = 0;
    std::size_t invalidChecks = 0;

    std::size_t collidingFootprintCount = 0;
    std::size_t collidingSegmentCount = 0;

    std::uint32_t firstObstacleId = 0;

    std::size_t firstObstacleIndex = kInvalidIndex;

    std::size_t firstSegmentIndex = kInvalidIndex;

    // Relative to the MPC prediction origin.
    // These are candidate occupancy intervals,
    // not exact physical impact times.

    double collisionStartTime =
        std::numeric_limits<double>::infinity();

    double collisionEndTime =
        std::numeric_limits<double>::infinity();

    std::array<
        bool,
        MPCFootprintPrediction::kMaxStates
    > footprintCollisions{};

    std::array<
        bool,
        MPCFootprintPrediction::kMaxSegments
    > segmentCollisions{};

    double processingMs = 0.0;

    bool valid = false;
    bool complete = false;

    bool hasCollision() const noexcept {

        return

            status ==
                PredictiveCollisionStatus::PredictedCollision ||

            status ==
                PredictiveCollisionStatus::CurrentOverlap;
    }
};

class PredictiveCollisionChecker {

private:

    static void accumulate(

        const PolygonCollisionResult& check,

        PredictiveCollisionResult& result

    ) noexcept {

        if (!check.isValid()) {
            ++result.invalidChecks;
        }

        if (check.broadPhaseRejected) {
            ++result.broadPhaseRejections;
        }

        result.satAxesTested += check.axesTested;
    }

    static void recordCollision(

        const WorldObstacleGeometry& obstacle,

        std::size_t obstacleIndex,

        std::size_t segmentIndex,

        double startTime,
        double endTime,

        PredictiveCollisionResult& result

    ) noexcept {

        if (

            startTime < result.collisionStartTime ||

            (startTime == result.collisionStartTime &&
             endTime < result.collisionEndTime)

        ) {

            result.firstObstacleId = obstacle.id;

            result.firstObstacleIndex = obstacleIndex;

            result.firstSegmentIndex = segmentIndex;

            result.collisionStartTime = startTime;
            result.collisionEndTime = endTime;
        }
    }

public:

    PredictiveCollisionResult evaluate(

        const MPCFootprintPrediction& prediction,

        const WorldObstacleSnapshot& obstacles,

        double simulationTime,

        double maxPredictionAge = 0.25,

        double maxObstacleAge = 0.15

    ) const noexcept {

        PredictiveCollisionResult result{};

        const auto start =
            std::chrono::steady_clock::now();

        result.assessmentTimestamp = simulationTime;

        auto finish = [&]() noexcept {

            result.processingMs =
                std::chrono::duration<double, std::milli>(

                    std::chrono::steady_clock::now() -
                    start

                ).count();

            return result;
        };

        // ==========================================
        // Validate prediction and obstacle inputs.
        // ==========================================

        const double predictionAge =
            simulationTime - prediction.timestamp;

        if (

            !prediction.valid ||

            !std::isfinite(predictionAge) ||

            !std::isfinite(maxPredictionAge) ||

            maxPredictionAge < 0.0 ||

            predictionAge < -1e-9 ||

            predictionAge > maxPredictionAge ||

            !obstacles.isFresh(
                simulationTime,
                maxObstacleAge
            ) ||

            prediction.footprintCount < 2 ||

            prediction.footprintCount >
                prediction.footprints.size() ||

            prediction.segmentCount !=
                prediction.footprintCount - 1 ||

            prediction.segmentCount >
                prediction.segments.size() ||

            obstacles.obstacleCount >
                obstacles.obstacles.size()

        ) {

            return finish();
        }

        result.predictionSequence =
            prediction.sequence;

        result.obstacleScanSequence =
            obstacles.scanSequence;

        result.predictionTimestamp =
            prediction.timestamp;

        result.obstacleTimestamp =
            obstacles.timestamp;

        result.predictionAge = predictionAge;

        result.obstacleAge =
            simulationTime - obstacles.timestamp;

        result.obstacleCount =
            obstacles.obstacleCount;

        // Validate prediction metadata even when
        // there are no detected obstacle clusters.

        for (std::size_t i = 0;
             i < prediction.footprintCount;
             ++i) {

            const auto& footprint =
                prediction.footprints[i];

            if (

                !footprint.valid ||

                !std::isfinite(footprint.time) ||

                (i > 0 &&
                 footprint.time <=
                     prediction.footprints[i - 1].time)

            ) {

                return finish();
            }

            // Self-check validates polygon geometry.

            if (!ConvexPolygonCollision::check(

                    footprint.corners, 4,
                    footprint.corners, 4

                ).isValid()) {

                return finish();
            }
        }

        for (std::size_t i = 0;
             i < prediction.segmentCount;
             ++i) {

            const auto& segment =
                prediction.segments[i];

            if (

                !segment.valid ||

                segment.vertexCount < 3 ||

                segment.vertexCount >
                    segment.vertices.size() ||

                !std::isfinite(segment.startTime) ||

                !std::isfinite(segment.endTime) ||

                segment.endTime <= segment.startTime ||

                std::abs(

                    segment.startTime -
                    prediction.footprints[i].time

                ) > 1e-9 ||

                std::abs(

                    segment.endTime -
                    prediction.footprints[i + 1].time

                ) > 1e-9

            ) {

                return finish();
            }

            if (!ConvexPolygonCollision::check(

                    segment.vertices,
                    segment.vertexCount,

                    segment.vertices,
                    segment.vertexCount

                ).isValid()) {

                return finish();
            }
        }

        result.valid = true;

        result.complete =

            obstacles.complete &&

            obstacles.rejectedCount == 0 &&

            obstacles.overflowCount == 0 &&

            obstacles.obstacleCount ==
                obstacles.inputClusterCount;

        // ==========================================
        // Evaluate each detected obstacle against
        // every footprint and every swept segment.
        // ==========================================

        for (std::size_t j = 0;
             j < obstacles.obstacleCount;
             ++j) {

            const auto& obstacle =
                obstacles.obstacles[j];

            if (

                !obstacle.valid ||

                obstacle.scanSequence !=
                    obstacles.scanSequence ||

                !std::isfinite(obstacle.timestamp) ||

                std::abs(

                    obstacle.timestamp -
                    obstacles.timestamp

                ) > 1e-9 ||

                obstacle.vertexCount < 3 ||

                obstacle.vertexCount >
                    obstacle.polygon.size()

            ) {

                ++result.invalidChecks;

                result.complete = false;

                continue;
            }

            // Discrete vehicle footprints.

            for (std::size_t i = 0;
                 i < prediction.footprintCount;
                 ++i) {

                const auto& footprint =
                    prediction.footprints[i];

                const auto check =
                    ConvexPolygonCollision::check(

                        footprint.corners,

                        footprint.corners.size(),

                        obstacle.polygon,

                        obstacle.vertexCount
                    );

                ++result.footprintChecks;

                accumulate(check, result);

                if (!check.intersects()) {
                    continue;
                }

                if (!result.footprintCollisions[i]) {

                    result.footprintCollisions[i] = true;

                    ++result.collidingFootprintCount;
                }

                recordCollision(

                    obstacle,
                    j,

                    PredictiveCollisionResult::kInvalidIndex,

                    footprint.time,
                    footprint.time,

                    result
                );
            }

            // Continuous swept occupancy.

            for (std::size_t i = 0;
                 i < prediction.segmentCount;
                 ++i) {

                const auto& segment =
                    prediction.segments[i];

                const auto check =
                    ConvexPolygonCollision::check(

                        segment.vertices,

                        segment.vertexCount,

                        obstacle.polygon,

                        obstacle.vertexCount
                    );

                ++result.sweptChecks;

                accumulate(check, result);

                if (!check.intersects()) {
                    continue;
                }

                if (!result.segmentCollisions[i]) {

                    result.segmentCollisions[i] = true;

                    ++result.collidingSegmentCount;
                }

                recordCollision(

                    obstacle,
                    j,
                    i,

                    segment.startTime,
                    segment.endTime,

                    result
                );
            }
        }

        if (result.invalidChecks > 0) {

            result.complete = false;
        }

        // Preserve positive detections even when
        // other parts of a snapshot are incomplete.

        if (result.footprintCollisions[0]) {

            result.status =
                PredictiveCollisionStatus::CurrentOverlap;

        } else if (

            result.collidingFootprintCount > 0 ||

            result.collidingSegmentCount > 0

        ) {

            result.status =
                PredictiveCollisionStatus::PredictedCollision;

        } else if (result.complete) {

            result.status =
                PredictiveCollisionStatus::NoDetectedOverlap;

        } else {

            result.status =
                PredictiveCollisionStatus::Unknown;
        }

        return finish();
    }
};

}  // namespace f1
