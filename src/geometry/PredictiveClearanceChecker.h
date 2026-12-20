#pragma once

#include "ConvexPolygonDistance.h"
#include "MPCFootprintPrediction.h"
#include "WorldObstacleSnapshot.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace f1 {

struct ClearanceMeasurement {

    static constexpr std::size_t kInvalidIndex =
        std::numeric_limits<std::size_t>::max();

    double distance =
        std::numeric_limits<double>::infinity();

    double startTime = 0.0;
    double endTime = 0.0;

    std::uint32_t obstacleId = 0;

    std::size_t obstacleIndex = kInvalidIndex;
    std::size_t segmentIndex = kInvalidIndex;

    FootprintPoint vehiclePoint{};
    FootprintPoint obstaclePoint{};

    bool witnessPointsValid = false;
    bool available = false;
};

struct PredictiveClearanceResult {

    std::uint64_t predictionSequence = 0;
    std::uint64_t obstacleScanSequence = 0;

    double assessmentTimestamp = 0.0;

    ClearanceMeasurement initialClearance{};

    ClearanceMeasurement minimumClearance{};

    std::array<
        ClearanceMeasurement,
        MPCFootprintPrediction::kMaxSegments
    > segmentClearances{};

    std::size_t segmentCount = 0;
    std::size_t obstacleCount = 0;

    std::size_t candidateChecks = 0;
    std::size_t exactChecks = 0;
    std::size_t prunedChecks = 0;
    std::size_t invalidChecks = 0;

    double processingMs = 0.0;

    bool valid = false;
    bool complete = false;
};

class PredictiveClearanceChecker {

private:

    struct Bounds {

        double minX = 0.0;
        double maxX = 0.0;

        double minY = 0.0;
        double maxY = 0.0;
    };

    template<std::size_t N>
    static Bounds getBounds(

        const std::array<FootprintPoint, N>& p,

        std::size_t count

    ) noexcept {

        Bounds bounds{

            p[0].x, p[0].x,

            p[0].y, p[0].y
        };

        for (std::size_t i = 1; i < count; ++i) {

            bounds.minX =
                std::min(bounds.minX, p[i].x);

            bounds.maxX =
                std::max(bounds.maxX, p[i].x);

            bounds.minY =
                std::min(bounds.minY, p[i].y);

            bounds.maxY =
                std::max(bounds.maxY, p[i].y);
        }

        return bounds;
    }

    static double lowerBound(

        const Bounds& a,

        const Bounds& b

    ) noexcept {

        const double dx = std::max({

            0.0,

            a.minX - b.maxX,

            b.minX - a.maxX
        });

        const double dy = std::max({

            0.0,

            a.minY - b.maxY,

            b.minY - a.maxY
        });

        return std::hypot(dx, dy);
    }

    template<std::size_t N>
    static bool validPolygon(

        const std::array<FootprintPoint, N>& p,

        std::size_t count

    ) noexcept {

        return ConvexPolygonCollision::check(

            p, count,

            p, count

        ).isValid();
    }

    static bool earlier(

        const ClearanceMeasurement& candidate,

        const ClearanceMeasurement& current

    ) noexcept {

        if (!candidate.available) {
            return false;
        }

        if (!current.available) {
            return true;
        }

        if (candidate.distance != current.distance) {

            return candidate.distance <
                   current.distance;
        }

        if (candidate.startTime != current.startTime) {

            return candidate.startTime <
                   current.startTime;
        }

        return candidate.endTime <
               current.endTime;
    }

    template<std::size_t N>
    static void evaluatePolygon(

        const std::array<FootprintPoint, N>& polygon,

        std::size_t vertexCount,

        const Bounds& polygonBounds,

        const WorldObstacleGeometry& obstacle,

        const Bounds& obstacleBounds,

        std::size_t obstacleIndex,

        std::size_t segmentIndex,

        double startTime,

        double endTime,

        ClearanceMeasurement& best,

        PredictiveClearanceResult& result

    ) noexcept {

        ++result.candidateChecks;

        const double bound = lowerBound(

            polygonBounds,

            obstacleBounds
        );

        if (!std::isfinite(bound)) {

            ++result.invalidChecks;

            result.complete = false;

            return;
        }

        // Small numerical tolerance avoids
        // pruning due to rounding at equal bounds.
        //
        // A zero clearance cannot be improved.

        constexpr double tolerance = 1e-8;

        if (

            best.available &&

            (best.distance == 0.0 ||

             bound > best.distance + tolerance)

        ) {

            ++result.prunedChecks;

            return;
        }

        ++result.exactChecks;

        const auto distance =
            ConvexPolygonDistance::calculate(

                polygon,
                vertexCount,

                obstacle.polygon,
                obstacle.vertexCount
            );

        if (!distance.valid) {

            ++result.invalidChecks;

            result.complete = false;

            return;
        }

        ClearanceMeasurement candidate{};

        candidate.distance = distance.distance;

        candidate.startTime = startTime;
        candidate.endTime = endTime;

        candidate.obstacleId = obstacle.id;

        candidate.obstacleIndex = obstacleIndex;

        candidate.segmentIndex = segmentIndex;

        candidate.vehiclePoint =
            distance.closestPointA;

        candidate.obstaclePoint =
            distance.closestPointB;

        candidate.witnessPointsValid =
            distance.closestPointsValid;

        candidate.available = true;

        if (earlier(candidate, best)) {

            best = candidate;
        }
    }

public:

    PredictiveClearanceResult evaluate(

        const MPCFootprintPrediction& prediction,

        const WorldObstacleSnapshot& obstacles,

        double simulationTime,

        double maxPredictionAge = 0.25,

        double maxObstacleAge = 0.15

    ) const noexcept {

        PredictiveClearanceResult result{};

        result.assessmentTimestamp =
            simulationTime;

        const auto start =
            std::chrono::steady_clock::now();

        auto finish = [&]() noexcept {

            result.processingMs =
                std::chrono::duration<
                    double,
                    std::milli
                >(

                    std::chrono::steady_clock::now() -
                    start

                ).count();

            return result;
        };

        // ==========================================
        // Validate prediction and obstacle inputs.
        // ==========================================

        const double age =
            simulationTime - prediction.timestamp;

        if (

            !prediction.valid ||

            !std::isfinite(age) ||

            !std::isfinite(maxPredictionAge) ||

            maxPredictionAge < 0.0 ||

            age < -1e-9 ||

            age > maxPredictionAge ||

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
                    prediction.footprints[i - 1].time) ||

                !validPolygon(

                    footprint.corners,

                    footprint.corners.size()
                )

            ) {

                return finish();
            }
        }

        const auto& initial =
            prediction.footprints[0];

        const auto initialBounds =
            getBounds(initial.corners, 4);

        std::array<
            Bounds,
            MPCFootprintPrediction::kMaxSegments
        > segmentBounds{};

        for (std::size_t i = 0;
             i < prediction.segmentCount;
             ++i) {

            const auto& segment =
                prediction.segments[i];

            if (

                !segment.valid ||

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

                ) > 1e-9 ||

                !validPolygon(

                    segment.vertices,

                    segment.vertexCount
                )

            ) {

                return finish();
            }

            segmentBounds[i] = getBounds(

                segment.vertices,

                segment.vertexCount
            );
        }

        result.valid = true;

        result.complete =

            obstacles.complete &&

            obstacles.rejectedCount == 0 &&

            obstacles.overflowCount == 0 &&

            obstacles.inputClusterCount ==
                obstacles.obstacleCount;

        result.predictionSequence =
            prediction.sequence;

        result.obstacleScanSequence =
            obstacles.scanSequence;

        result.obstacleCount =
            obstacles.obstacleCount;

        result.segmentCount =
            prediction.segmentCount;

        // ==========================================
        // Assess initial footprint and swept
        // clearance against all detected obstacles.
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

                !validPolygon(

                    obstacle.polygon,

                    obstacle.vertexCount
                )

            ) {

                ++result.invalidChecks;

                result.complete = false;

                continue;
            }

            // Derive bounds directly from vertices
            // rather than trust external metadata.

            const auto obstacleBounds =
                getBounds(

                    obstacle.polygon,

                    obstacle.vertexCount
                );

            evaluatePolygon(

                initial.corners,

                initial.corners.size(),

                initialBounds,

                obstacle,

                obstacleBounds,

                j,

                ClearanceMeasurement::kInvalidIndex,

                initial.time,

                initial.time,

                result.initialClearance,

                result
            );

            for (std::size_t i = 0;
                 i < prediction.segmentCount;
                 ++i) {

                const auto& segment =
                    prediction.segments[i];

                evaluatePolygon(

                    segment.vertices,

                    segment.vertexCount,

                    segmentBounds[i],

                    obstacle,

                    obstacleBounds,

                    j,

                    i,

                    segment.startTime,

                    segment.endTime,

                    result.segmentClearances[i],

                    result
                );
            }
        }

        // Find minimum clearance over the complete
        // prediction horizon.

        result.minimumClearance =
            result.initialClearance;

        for (std::size_t i = 0;
             i < result.segmentCount;
             ++i) {

            if (earlier(

                    result.segmentClearances[i],

                    result.minimumClearance

                )) {

                result.minimumClearance =
                    result.segmentClearances[i];
            }
        }

        return finish();
    }
};

}  // namespace f1
