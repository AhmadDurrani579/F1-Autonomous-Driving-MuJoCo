#pragma once

#include "WorldObstacleSnapshot.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace f1 {

enum class ForwardHazardStatus {

    Unknown,

    NoDetectedObstacle,

    ObstacleAhead,

    InitialStripOverlap
};

struct ForwardHazardQuery {

    double x = 0.0;
    double y = 0.0;
    double heading = 0.0;

    // Passed by the caller using the existing
    // vehicle footprint dimensions.

    double front = 0.0;
    double rear = 0.0;
    double left = 0.0;
    double right = 0.0;

    // Measured forward from the vehicle front.

    double lookaheadDistance = 0.0;

    bool isValid() const noexcept {

        return

            std::isfinite(x) &&
            std::isfinite(y) &&
            std::isfinite(heading) &&

            std::isfinite(front) &&
            std::isfinite(rear) &&
            std::isfinite(left) &&
            std::isfinite(right) &&

            std::isfinite(lookaheadDistance) &&

            front > 0.0 &&
            rear > 0.0 &&
            left > 0.0 &&
            right > 0.0 &&

            lookaheadDistance >= 0.0;
    }
};

struct ForwardHazardResult {

    ForwardHazardStatus status =
        ForwardHazardStatus::Unknown;

    double assessmentTimestamp = 0.0;

    double obstacleTimestamp = 0.0;

    std::uint64_t scanSequence = 0;

    std::uint32_t obstacleId = 0;

    std::size_t obstacleIndex =
        std::numeric_limits<std::size_t>::max();

    double obstacleDistance =
        std::numeric_limits<double>::infinity();

    double lookaheadDistance = 0.0;

    std::size_t obstaclesChecked = 0;

    std::size_t invalidObstacles = 0;

    bool valid = false;

    bool complete = false;

    bool hasObstacle() const noexcept {

        return

            status == ForwardHazardStatus::ObstacleAhead ||

            status == ForwardHazardStatus::InitialStripOverlap;
    }
};

class ForwardHazardChecker {

private:

    struct Point {

        double x = 0.0;
        double y = 0.0;
    };

public:

    static ForwardHazardResult evaluate(

        const ForwardHazardQuery& query,

        const WorldObstacleSnapshot& snapshot,

        double simulationTime,

        double maximumAge = 0.15

    ) noexcept {

        ForwardHazardResult result{};

        result.assessmentTimestamp =
            simulationTime;

        result.obstacleTimestamp =
            snapshot.timestamp;

        result.scanSequence =
            snapshot.scanSequence;

        result.lookaheadDistance =
            query.lookaheadDistance;

        if (!query.isValid() ||

            !snapshot.isFresh(
                simulationTime,
                maximumAge
            ) ||

            snapshot.obstacleCount >
                snapshot.obstacles.size()) {

            return result;
        }

        const double c = std::cos(query.heading);

        const double s = std::sin(query.heading);

        const double stripMinimum = -query.right;

        const double stripMaximum = query.left;

        constexpr double tolerance = 1e-9;

        result.valid = true;

        result.complete = snapshot.complete;

        for (std::size_t index = 0;

             index < snapshot.obstacleCount;

             ++index) {

            const auto& obstacle =
                snapshot.obstacles[index];

            ++result.obstaclesChecked;

            if (!obstacle.valid ||

                obstacle.vertexCount < 3 ||

                obstacle.vertexCount >
                    obstacle.polygon.size() ||

                obstacle.scanSequence !=
                    snapshot.scanSequence ||

                !std::isfinite(obstacle.timestamp) ||

                std::abs(
                    obstacle.timestamp -
                    snapshot.timestamp
                ) > tolerance) {

                ++result.invalidObstacles;

                result.complete = false;

                continue;
            }

            std::array<
                Point,
                WorldObstacleGeometry::kMaxVertices
            > local{};

            bool geometryValid = true;

            for (std::size_t i = 0;

                 i < obstacle.vertexCount;

                 ++i) {

                const double dx =
                    obstacle.polygon[i].x - query.x;

                const double dy =
                    obstacle.polygon[i].y - query.y;

                local[i].x = c * dx + s * dy;

                local[i].y = -s * dx + c * dy;

                geometryValid =

                    geometryValid &&

                    std::isfinite(local[i].x) &&

                    std::isfinite(local[i].y);
            }

            double doubledArea = 0.0;

            for (std::size_t i = 1;

                 i + 1 < obstacle.vertexCount;

                 ++i) {

                const double ax =
                    local[i].x - local[0].x;

                const double ay =
                    local[i].y - local[0].y;

                const double bx =
                    local[i + 1].x - local[0].x;

                const double by =
                    local[i + 1].y - local[0].y;

                doubledArea += ax * by - ay * bx;
            }

            if (!geometryValid ||

                !std::isfinite(doubledArea) ||

                std::abs(doubledArea) < 1e-12) {

                ++result.invalidObstacles;

                result.complete = false;

                continue;
            }

            double minimumX =
                std::numeric_limits<double>::infinity();

            double maximumX =
                -std::numeric_limits<double>::infinity();

            auto collect = [&](double x) {

                minimumX = std::min(minimumX, x);

                maximumX = std::max(maximumX, x);
            };

            // Collect polygon vertices inside the
            // lateral strip and intersections between
            // polygon edges and strip boundaries.

            for (std::size_t i = 0;

                 i < obstacle.vertexCount;

                 ++i) {

                const Point& a = local[i];

                const Point& b = local[
                    (i + 1) % obstacle.vertexCount
                ];

                if (a.y >= stripMinimum - tolerance &&

                    a.y <= stripMaximum + tolerance) {

                    collect(a.x);
                }

                const double dy = b.y - a.y;

                if (std::abs(dy) <= tolerance) {

                    continue;
                }

                for (double boundary :

                     {stripMinimum, stripMaximum}) {

                    const double fraction =

                        (boundary - a.y) / dy;

                    if (fraction >= 0.0 &&

                        fraction <= 1.0) {

                        collect(

                            a.x +

                            fraction * (b.x - a.x)
                        );
                    }
                }
            }

            // No intersection with the lateral strip.

            if (!std::isfinite(minimumX) ||

                !std::isfinite(maximumX)) {

                continue;
            }

            // Obstacle lies entirely behind the vehicle.

            if (maximumX < -query.rear - tolerance) {

                continue;
            }

            const double distance =

                std::max(

                    0.0,

                    minimumX - query.front
                );

            if (distance >

                query.lookaheadDistance + tolerance) {

                continue;
            }

            if (distance < result.obstacleDistance ||

                (distance == result.obstacleDistance &&

                 obstacle.id < result.obstacleId)) {

                result.obstacleDistance = distance;

                result.obstacleId = obstacle.id;

                result.obstacleIndex = index;
            }
        }

        if (std::isfinite(result.obstacleDistance)) {

            result.status =

                result.obstacleDistance <= tolerance

                    ? ForwardHazardStatus::InitialStripOverlap

                    : ForwardHazardStatus::ObstacleAhead;

        } else if (result.complete) {

            result.status =

                ForwardHazardStatus::NoDetectedObstacle;
        }

        return result;
    }
};

}  // namespace f1
