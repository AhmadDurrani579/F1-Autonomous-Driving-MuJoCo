#pragma once

#include "GroundSurfaceReconstructor.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

struct ContinuousCorridorMatch
{
    GroundSurfaceVertex left;
    GroundSurfaceVertex right;

    std::size_t segmentIndex = 0;

    double interpolation = 0.0;
    double centreError = 0.0;
    double leftError = 0.0;
    double rightError = 0.0;
    double widthError = 0.0;
    double directionError = 0.0;

    double score =
        std::numeric_limits<double>::max();

    bool valid = false;
};

class ContinuousCorridorAssociation
{
public:

    static constexpr double kMaxSegmentLength = 3.5;

    static constexpr double kMaxWidthError = 0.15;

    static constexpr double kMaxDirectionError =
        25.0 * 3.14159265358979323846 / 180.0;

    bool match(

        const GroundSurfaceMesh& history,

        const GroundSurfaceVertex& currentLeft,

        const GroundSurfaceVertex& currentRight,

        std::size_t startSegment,

        double minimumProgress,

        double associationGate,

        ContinuousCorridorMatch& result

    ) const
    {
        result = ContinuousCorridorMatch{};

        if (!history.statistics.valid ||

            history.vertices.size() < 4 ||

            history.vertices.size() % 2 != 0 ||

            !finiteVertex(currentLeft) ||

            !finiteVertex(currentRight) ||

            !std::isfinite(associationGate) ||

            associationGate <= 0.0) {

            return false;
        }

        const double cx =
            0.5 * (
                currentLeft.x +
                currentRight.x
            );

        const double cy =
            0.5 * (
                currentLeft.y +
                currentRight.y
            );

        const double currentDX =
            currentLeft.x -
            currentRight.x;

        const double currentDY =
            currentLeft.y -
            currentRight.y;

        const double currentWidth =
            std::hypot(
                currentDX,
                currentDY
            );

        if (currentWidth < 1e-6) {

            return false;
        }

        // Forward tangent derived from the
        // right-to-left cross-section normal.

        const double currentHeading =
            std::atan2(
                -currentDX,
                currentDY
            );

        const std::size_t sectionCount =
            history.vertices.size() / 2;

        for (

            std::size_t j = startSegment;

            j + 1 < sectionCount;

            ++j
        ) {

            const std::size_t base = 2 * j;

            // Do not interpolate across
            // unconnected historical sections.

            if (!connectedSegment(
                    history,
                    base
                )) {

                continue;
            }

            const auto& l0 =
                history.vertices[base];

            const auto& r0 =
                history.vertices[base + 1];

            const auto& l1 =
                history.vertices[base + 2];

            const auto& r1 =
                history.vertices[base + 3];

            if (!finiteVertex(l0) ||
                !finiteVertex(r0) ||
                !finiteVertex(l1) ||
                !finiteVertex(r1)) {

                continue;
            }

            const double ax =
                0.5 * (l0.x + r0.x);

            const double ay =
                0.5 * (l0.y + r0.y);

            const double bx =
                0.5 * (l1.x + r1.x);

            const double by =
                0.5 * (l1.y + r1.y);

            const double dx = bx - ax;

            const double dy = by - ay;

            const double lengthSquared =
                dx * dx + dy * dy;

            if (lengthSquared < 1e-8 ||

                lengthSquared >
                    kMaxSegmentLength *
                    kMaxSegmentLength) {

                continue;
            }

            // ==============================
            // 1. Continuous segment projection
            // ==============================

            const double rawT =

                (
                    (cx - ax) * dx +

                    (cy - ay) * dy

                ) / lengthSquared;

            // Reject extrapolation rather
            // than extending the old segment.

            if (rawT < -1e-6 ||
                rawT > 1.0 + 1e-6) {

                continue;
            }

            const double t =
                std::clamp(
                    rawT,
                    0.0,
                    1.0
                );

            const double progress =
                static_cast<double>(j) + t;

            if (progress + 1e-6 <
                minimumProgress) {

                continue;
            }

            const double px =
                ax + t * dx;

            const double py =
                ay + t * dy;

            const double centreError =
                std::hypot(

                    cx - px,

                    cy - py
                );

            if (centreError >
                associationGate) {

                continue;
            }

            // ==============================
            // 2. Interpolate both boundaries
            // ==============================

            const auto left =
                interpolate(l0, l1, t);

            const auto right =
                interpolate(r0, r1, t);

            const double leftError =
                std::hypot(

                    currentLeft.x - left.x,

                    currentLeft.y - left.y
                );

            const double rightError =
                std::hypot(

                    currentRight.x - right.x,

                    currentRight.y - right.y
                );

            if (leftError > associationGate ||

                rightError > associationGate) {

                continue;
            }

            // ==============================
            // 3. Width consistency
            // ==============================

            const double oldDX =
                left.x - right.x;

            const double oldDY =
                left.y - right.y;

            const double oldWidth =
                std::hypot(
                    oldDX,
                    oldDY
                );

            if (oldWidth < 1e-6) {

                continue;
            }

            const double widthError =

                std::abs(
                    oldWidth - currentWidth
                ) / currentWidth;

            if (widthError > kMaxWidthError) {

                continue;
            }

            // ==============================
            // 4. Direction consistency
            // ==============================

            const double oldHeading =
                std::atan2(
                    -oldDX,
                    oldDY
                );

            const double directionError =
                std::abs(

                    std::remainder(

                        currentHeading -
                            oldHeading,

                        2.0 *
                        3.14159265358979323846
                    )
                );

            if (directionError >
                kMaxDirectionError) {

                continue;
            }

            // Reject reversed historical
            // centreline progression.

            const double forwardAlignment =

                dx * std::cos(currentHeading) +

                dy * std::sin(currentHeading);

            if (forwardAlignment <= 0.0) {

                continue;
            }

            // ==============================
            // 5. Select strongest association
            // ==============================

            const double score =

                centreError +

                0.5 * (leftError + rightError) +

                2.0 * widthError +

                directionError;

            if (score >= result.score) {

                continue;
            }

            result.left = left;
            result.right = right;

            result.segmentIndex = j;

            result.interpolation = t;

            result.centreError =
                centreError;

            result.leftError =
                leftError;

            result.rightError =
                rightError;

            result.widthError =
                widthError;

            result.directionError =
                directionError;

            result.score = score;

            result.valid = true;
        }

        return result.valid;
    }

private:

    static bool finiteVertex(
        const GroundSurfaceVertex& v)
    {
        return

            std::isfinite(v.x) &&

            std::isfinite(v.y) &&

            std::isfinite(v.z) &&

            std::isfinite(v.confidence);
    }

    static GroundSurfaceVertex interpolate(

        const GroundSurfaceVertex& a,

        const GroundSurfaceVertex& b,

        double t)
    {
        GroundSurfaceVertex out;

        out.x = static_cast<float>(
            a.x + t * (b.x - a.x)
        );

        out.y = static_cast<float>(
            a.y + t * (b.y - a.y)
        );

        out.z = static_cast<float>(
            a.z + t * (b.z - a.z)
        );

        // Conservative confidence:
        // use the weaker endpoint.

        out.confidence =
            std::min(
                a.confidence,
                b.confidence
            );

        return out;
    }

    static bool connectedSegment(

        const GroundSurfaceMesh& mesh,

        std::size_t base)
    {
        // Confirm that both triangles of
        // this cross-section pair exist.

        bool first = false;

        bool second = false;

        for (

            std::size_t k = 0;

            k + 2 < mesh.indices.size();

            k += 3
        ) {

            const auto a = mesh.indices[k];

            const auto b = mesh.indices[k + 1];

            const auto c = mesh.indices[k + 2];

            if (

                a == base &&

                b == base + 1 &&

                c == base + 2
            ) {

                first = true;
            }

            if (

                a == base + 1 &&

                b == base + 3 &&

                c == base + 2
            ) {

                second = true;
            }

            if (first && second) {

                return true;
            }
        }

        return false;
    }
};
