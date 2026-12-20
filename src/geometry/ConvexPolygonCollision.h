#pragma once

#include "VehicleFootprint.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>

namespace f1 {

enum class PolygonCollisionStatus {

    Invalid,
    Separated,
    Intersecting
};

struct PolygonCollisionResult {

    PolygonCollisionStatus status =
        PolygonCollisionStatus::Invalid;

    std::size_t axesTested = 0;

    bool broadPhaseRejected = false;

    bool isValid() const noexcept {

        return status !=
            PolygonCollisionStatus::Invalid;
    }

    bool intersects() const noexcept {

        return status ==
            PolygonCollisionStatus::Intersecting;
    }
};

class ConvexPolygonCollision {

private:

    static constexpr double kTolerance = 1e-8;

    struct Bounds {

        double minX;
        double maxX;

        double minY;
        double maxY;
    };

    static double cross(

        const FootprintPoint& a,
        const FootprintPoint& b,
        const FootprintPoint& c

    ) noexcept {

        return

            (b.x - a.x) * (c.y - a.y) -

            (b.y - a.y) * (c.x - a.x);
    }

    template<std::size_t N>
    static bool validate(

        const std::array<FootprintPoint, N>& p,

        std::size_t count

    ) noexcept {

        if (count < 3 || count > N) {
            return false;
        }

        for (std::size_t i = 0; i < count; ++i) {

            if (!std::isfinite(p[i].x) ||
                !std::isfinite(p[i].y)) {

                return false;
            }
        }

        // Calculate signed polygon area using
        // coordinates relative to the first vertex.

        double twiceArea = 0.0;

        for (std::size_t i = 1;
             i + 1 < count;
             ++i) {

            twiceArea += cross(

                p[0],
                p[i],
                p[i + 1]
            );
        }

        if (!std::isfinite(twiceArea) ||
            std::abs(twiceArea) <= 1e-12) {

            return false;
        }

        const double winding =
            twiceArea > 0.0 ? 1.0 : -1.0;

        // Every vertex must lie on the interior
        // side of every polygon edge.
        //
        // Accept clockwise and counterclockwise
        // convex polygons.

        for (std::size_t i = 0; i < count; ++i) {

            const auto& a = p[i];

            const auto& b =
                p[(i + 1) % count];

            const double length = std::hypot(

                b.x - a.x,

                b.y - a.y
            );

            if (!std::isfinite(length) ||
                length <= 1e-12) {

                return false;
            }

            for (std::size_t j = 0;
                 j < count;
                 ++j) {

                const double side =

                    winding *
                    cross(a, b, p[j]) /
                    length;

                if (!std::isfinite(side) ||
                    side < -kTolerance) {

                    return false;
                }
            }
        }

        return true;
    }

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

    template<std::size_t N>
    static bool project(

        const std::array<FootprintPoint, N>& p,

        std::size_t count,

        const FootprintPoint& origin,

        double axisX,
        double axisY,

        double& minimum,
        double& maximum

    ) noexcept {

        minimum =
            std::numeric_limits<double>::infinity();

        maximum = -minimum;

        for (std::size_t i = 0; i < count; ++i) {

            const double projection =

                (p[i].x - origin.x) * axisX +

                (p[i].y - origin.y) * axisY;

            if (!std::isfinite(projection)) {
                return false;
            }

            minimum = std::min(

                minimum, projection
            );

            maximum = std::max(

                maximum, projection
            );
        }

        return true;
    }

public:

    template<std::size_t A, std::size_t B>
    static PolygonCollisionResult check(

        const std::array<FootprintPoint, A>& a,

        std::size_t countA,

        const std::array<FootprintPoint, B>& b,

        std::size_t countB

    ) noexcept {

        PolygonCollisionResult result{};

        // Invalid geometry must never be reported
        // as a collision-free result.

        if (!validate(a, countA) ||
            !validate(b, countB)) {

            return result;
        }

        const auto boundsA =
            getBounds(a, countA);

        const auto boundsB =
            getBounds(b, countB);

        // Broad phase: reject distant polygons
        // before performing SAT projections.

        if (

            boundsA.maxX <
                boundsB.minX - kTolerance ||

            boundsB.maxX <
                boundsA.minX - kTolerance ||

            boundsA.maxY <
                boundsB.minY - kTolerance ||

            boundsB.maxY <
                boundsA.minY - kTolerance

        ) {

            result.status =
                PolygonCollisionStatus::Separated;

            result.broadPhaseRejected = true;

            return result;
        }

        // Common local origin improves numerical
        // stability for large world coordinates.

        const auto origin = a[0];

        auto testAxes = [&](

            const auto& polygon,

            std::size_t count

        ) noexcept -> PolygonCollisionStatus {

            for (std::size_t i = 0;
                 i < count;
                 ++i) {

                const auto& p = polygon[i];

                const auto& q =
                    polygon[(i + 1) % count];

                const double dx = q.x - p.x;
                const double dy = q.y - p.y;

                const double length =
                    std::hypot(dx, dy);

                if (!std::isfinite(length) ||
                    length <= 1e-12) {

                    return PolygonCollisionStatus::Invalid;
                }

                // Normalized perpendicular edge.

                const double axisX = -dy / length;
                const double axisY =  dx / length;

                double minA, maxA;
                double minB, maxB;

                if (!project(

                        a, countA, origin,

                        axisX, axisY,

                        minA, maxA

                    ) ||

                    !project(

                        b, countB, origin,

                        axisX, axisY,

                        minB, maxB

                    )) {

                    return PolygonCollisionStatus::Invalid;
                }

                ++result.axesTested;

                // Touching polygons count as
                // intersecting.

                if (

                    maxA < minB - kTolerance ||

                    maxB < minA - kTolerance

                ) {

                    return PolygonCollisionStatus::Separated;
                }
            }

            return PolygonCollisionStatus::Intersecting;
        };

        // SAT requires edge normals from BOTH
        // polygons, not just the vehicle.

        result.status = testAxes(a, countA);

        if (result.status !=
            PolygonCollisionStatus::Intersecting) {

            return result;
        }

        result.status = testAxes(b, countB);

        return result;
    }
};

}  // namespace f1
