#pragma once

#include "ConvexPolygonCollision.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>

namespace f1 {

struct PolygonDistanceResult {

    double distance =
        std::numeric_limits<double>::infinity();

    FootprintPoint closestPointA{};
    FootprintPoint closestPointB{};

    bool intersecting = false;
    bool closestPointsValid = false;
    bool valid = false;
};

class ConvexPolygonDistance {

private:

    static bool pointToSegment(

        const FootprintPoint& point,

        const FootprintPoint& a,
        const FootprintPoint& b,

        FootprintPoint& closest,

        double& distance

    ) noexcept {

        const double dx = b.x - a.x;
        const double dy = b.y - a.y;

        const double length =
            std::hypot(dx, dy);

        if (!std::isfinite(length) ||
            length <= 1e-12) {

            return false;
        }

        const double ux = dx / length;
        const double uy = dy / length;

        const double projection =

            (point.x - a.x) * ux +

            (point.y - a.y) * uy;

        if (!std::isfinite(projection)) {
            return false;
        }

        const double t = std::clamp(

            projection,

            0.0,

            length
        );

        closest = {

            a.x + t * ux,

            a.y + t * uy
        };

        distance = std::hypot(

            point.x - closest.x,

            point.y - closest.y
        );

        return std::isfinite(distance) &&
               std::isfinite(closest.x) &&
               std::isfinite(closest.y);
    }

public:

    template<std::size_t A, std::size_t B>
    static PolygonDistanceResult calculate(

        const std::array<FootprintPoint, A>& a,

        std::size_t countA,

        const std::array<FootprintPoint, B>& b,

        std::size_t countB

    ) noexcept {

        PolygonDistanceResult result{};

        const auto collision =
            ConvexPolygonCollision::check(

                a, countA,

                b, countB
            );

        if (!collision.isValid()) {
            return result;
        }

        if (collision.intersects()) {

            result.distance = 0.0;

            result.intersecting = true;

            result.valid = true;

            // Intersection witness points are
            // deliberately not estimated here.

            return result;
        }

        // Every vertex of polygon A against
        // every edge of polygon B.

        for (std::size_t i = 0;
             i < countA;
             ++i) {

            for (std::size_t j = 0;
                 j < countB;
                 ++j) {

                FootprintPoint closest{};

                double distance = 0.0;

                if (!pointToSegment(

                        a[i],

                        b[j],

                        b[(j + 1) % countB],

                        closest,

                        distance

                    )) {

                    return PolygonDistanceResult{};
                }

                if (distance < result.distance) {

                    result.distance = distance;

                    result.closestPointA = a[i];

                    result.closestPointB = closest;
                }
            }
        }

        // Every vertex of polygon B against
        // every edge of polygon A.

        for (std::size_t i = 0;
             i < countB;
             ++i) {

            for (std::size_t j = 0;
                 j < countA;
                 ++j) {

                FootprintPoint closest{};

                double distance = 0.0;

                if (!pointToSegment(

                        b[i],

                        a[j],

                        a[(j + 1) % countA],

                        closest,

                        distance

                    )) {

                    return PolygonDistanceResult{};
                }

                if (distance < result.distance) {

                    result.distance = distance;

                    result.closestPointA = closest;

                    result.closestPointB = b[i];
                }
            }
        }

        result.valid =
            std::isfinite(result.distance);

        result.closestPointsValid =
            result.valid;

        return result;
    }
};

}  // namespace f1
