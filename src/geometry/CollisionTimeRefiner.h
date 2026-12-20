#pragma once

#include "PredictiveCollisionChecker.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace f1 {

enum class CollisionTimeStatus {

    Unknown,
    NoCandidate,
    PotentialInterval,
    InitialOverlap
};

struct CollisionTimeResult {

    CollisionTimeStatus status =
        CollisionTimeStatus::Unknown;

    PredictiveCollisionResult coarse{};

    std::uint32_t obstacleId = 0;

    std::size_t obstacleIndex =
        std::numeric_limits<std::size_t>::max();

    std::size_t segmentIndex =
        std::numeric_limits<std::size_t>::max();

    // Relative to the MPC prediction timestamp.

    double lowerTime =
        std::numeric_limits<double>::infinity();

    double upperTime =
        std::numeric_limits<double>::infinity();

    // Relative to assessment time.
    // Negative values indicate elapsed time.

    double lowerFromNow =
        std::numeric_limits<double>::infinity();

    double upperFromNow =
        std::numeric_limits<double>::infinity();

    double resolution = 0.0;

    std::size_t polygonChecks = 0;

    std::size_t intervalsTested = 0;

    std::size_t maximumDepth = 0;

    double processingMs = 0.0;

    bool budgetExhausted = false;

    bool valid = false;
};

class CollisionTimeRefiner {

private:

    enum class SearchStatus {

        None,
        Found,
        Unknown
    };

    static MPCPredictionPoint interpolate(

        const MPCPredictionPoint& a,

        const MPCPredictionPoint& b,

        double fraction

    ) noexcept {

        if (fraction <= 0.0) {
            return a;
        }

        if (fraction >= 1.0) {
            return b;
        }

        constexpr double twoPi =
            6.28318530717958647692;

        auto lerp = [fraction](double x, double y) {

            return x + fraction * (y - x);
        };

        MPCPredictionPoint point{};

        point.time = lerp(a.time, b.time);

        point.x = lerp(a.x, b.x);
        point.y = lerp(a.y, b.y);

        // Shortest-angle interpolation.

        const double delta = std::remainder(

            b.heading - a.heading,

            twoPi
        );

        point.heading =

            a.heading + fraction * delta;

        point.vx = lerp(a.vx, b.vx);
        point.vy = lerp(a.vy, b.vy);

        point.yawRate =
            lerp(a.yawRate, b.yawRate);

        return point;
    }

    static SearchStatus search(

        const MPCPredictionSnapshot& source,

        const WorldObstacleSnapshot& obstacles,

        const VehicleFootprintDimensions& dimensions,

        std::size_t segmentIndex,

        double fractionA,

        double fractionB,

        double simulationTime,

        double targetResolution,

        std::size_t depth,

        std::size_t maxChecks,

        CollisionTimeResult& result

    ) noexcept {

        constexpr std::size_t maxDepth = 16;

        ++result.intervalsTested;

        result.maximumDepth = std::max(

            result.maximumDepth,

            depth
        );

        const auto& originalA =
            source.states[segmentIndex];

        const auto& originalB =
            source.states[segmentIndex + 1];

        const auto a = interpolate(

            originalA,

            originalB,

            fractionA
        );

        const auto b = interpolate(

            originalA,

            originalB,

            fractionB
        );

        MPCPredictionSnapshot local{};

        local.valid = true;

        local.timestamp = source.timestamp;
        local.sequence = source.sequence;

        local.dt = b.time - a.time;

        local.stateCount = 2;

        local.states[0] = a;
        local.states[1] = b;

        // Reuse the validated swept-envelope
        // generator for every subinterval.

        MPCFootprintPrediction occupancy;

        if (!occupancy.build(

                local,

                simulationTime,

                dimensions

            )) {

            return SearchStatus::Unknown;
        }

        const auto& swept =
            occupancy.segments[0];

        std::size_t hitIndex =
            std::numeric_limits<std::size_t>::max();

        for (std::size_t j = 0;
             j < obstacles.obstacleCount;
             ++j) {

            if (result.polygonChecks >= maxChecks) {

                result.budgetExhausted = true;

                return SearchStatus::Unknown;
            }

            const auto& obstacle =
                obstacles.obstacles[j];

            const auto check =
                ConvexPolygonCollision::check(

                    swept.vertices,

                    swept.vertexCount,

                    obstacle.polygon,

                    obstacle.vertexCount
                );

            ++result.polygonChecks;

            if (!check.isValid()) {

                return SearchStatus::Unknown;
            }

            if (check.intersects()) {

                hitIndex = j;

                break;
            }
        }

        if (hitIndex ==
            std::numeric_limits<std::size_t>::max()) {

            return SearchStatus::None;
        }

        const double duration =
            b.time - a.time;

        if (duration <= targetResolution) {

            result.segmentIndex = segmentIndex;

            result.obstacleIndex = hitIndex;

            result.obstacleId =
                obstacles.obstacles[hitIndex].id;

            result.lowerTime = a.time;
            result.upperTime = b.time;

            result.resolution = duration;

            return SearchStatus::Found;
        }

        if (depth >= maxDepth) {

            return SearchStatus::Unknown;
        }

        const double midpoint =

            fractionA +

            0.5 * (fractionB - fractionA);

        // Always investigate the earlier
        // interval first.

        const auto left = search(

            source,
            obstacles,
            dimensions,

            segmentIndex,

            fractionA,
            midpoint,

            simulationTime,
            targetResolution,

            depth + 1,

            maxChecks,

            result
        );

        if (left != SearchStatus::None) {

            return left;
        }

        // Earlier interval was rejected.
        // Examine the later interval.

        return search(

            source,
            obstacles,
            dimensions,

            segmentIndex,

            midpoint,
            fractionB,

            simulationTime,
            targetResolution,

            depth + 1,

            maxChecks,

            result
        );
    }

public:

    CollisionTimeResult evaluate(

        const MPCPredictionSnapshot& snapshot,

        const WorldObstacleSnapshot& obstacles,

        double simulationTime,

        double targetResolution = 0.001,

        std::size_t maxChecks = 200000,

        VehicleFootprintDimensions dimensions = {}

    ) const noexcept {

        CollisionTimeResult result{};

        const auto start =
            std::chrono::steady_clock::now();

        auto finish = [&]() noexcept {

            if (std::isfinite(result.lowerTime) &&
                std::isfinite(result.upperTime)) {

                const double age =

                    simulationTime -
                    snapshot.timestamp;

                result.lowerFromNow =
                    result.lowerTime - age;

                result.upperFromNow =
                    result.upperTime - age;
            }

            result.processingMs =
                std::chrono::duration<double, std::milli>(

                    std::chrono::steady_clock::now() -
                    start

                ).count();

            return result;
        };

        if (

            !std::isfinite(targetResolution) ||

            targetResolution <= 0.0 ||

            maxChecks == 0 ||

            !dimensions.isValid() ||

            snapshot.stateCount < 2 ||

            snapshot.stateCount >
                snapshot.states.size() ||

            std::abs(snapshot.states[0].time) > 1e-9

        ) {

            return finish();
        }

        MPCFootprintPrediction prediction;

        if (!prediction.build(

                snapshot,

                simulationTime,

                dimensions

            )) {

            return finish();
        }

        PredictiveCollisionChecker checker;

        result.coarse = checker.evaluate(

            prediction,

            obstacles,

            simulationTime
        );

        // Preserve the coarse result even when
        // refinement cannot be completed.

        if (!result.coarse.valid ||
            !result.coarse.complete) {

            return finish();
        }

        if (result.coarse.status ==
            PredictiveCollisionStatus::NoDetectedOverlap) {

            result.status =
                CollisionTimeStatus::NoCandidate;

            result.valid = true;

            return finish();
        }

        if (result.coarse.status ==
            PredictiveCollisionStatus::CurrentOverlap) {

            result.status =
                CollisionTimeStatus::InitialOverlap;

            result.obstacleId =
                result.coarse.firstObstacleId;

            result.obstacleIndex =
                result.coarse.firstObstacleIndex;

            result.lowerTime = 0.0;
            result.upperTime = 0.0;

            result.valid = true;

            return finish();
        }

        // Search all candidate segments in
        // chronological order.

        for (std::size_t i = 0;
             i < prediction.segmentCount;
             ++i) {

            // Include discrete endpoint flags
            // as an additional consistency guard.

            if (

                !result.coarse.segmentCollisions[i] &&

                !result.coarse.footprintCollisions[i] &&

                !result.coarse.footprintCollisions[i + 1]

            ) {

                continue;
            }

            const auto found = search(

                snapshot,

                obstacles,

                dimensions,

                i,

                0.0,
                1.0,

                simulationTime,

                targetResolution,

                0,

                maxChecks,

                result
            );

            if (found == SearchStatus::Unknown) {

                return finish();
            }

            if (found == SearchStatus::Found) {

                result.status =
                    CollisionTimeStatus::PotentialInterval;

                result.valid = true;

                return finish();
            }

            // A coarse swept-envelope overlap
            // may disappear after subdivision.
        }

        result.status =
            CollisionTimeStatus::NoCandidate;

        result.valid = true;

        return finish();
    }
};

}  // namespace f1
