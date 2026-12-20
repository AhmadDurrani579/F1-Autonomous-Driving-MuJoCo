#pragma once

#include "VehicleFootprint.h"
#include "../controllers/MPCPredictionSnapshot.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace f1 {

struct SweptFootprintSegment {

    static constexpr std::size_t kMaxVertices = 8;

    std::array<
        FootprintPoint,
        kMaxVertices
    > vertices{};

    std::size_t vertexCount = 0;

    double startTime = 0.0;
    double endTime = 0.0;

    double rotationPadding = 0.0;

    bool valid = false;
};

struct MPCFootprintPrediction {

    static constexpr std::size_t kMaxStates =
        MPCPredictionSnapshot::kMaxHorizon + 1;

    static constexpr std::size_t kMaxSegments =
        MPCPredictionSnapshot::kMaxHorizon;

    std::array<
        VehicleFootprint,
        kMaxStates
    > footprints{};

    std::array<
        SweptFootprintSegment,
        kMaxSegments
    > segments{};

    std::size_t footprintCount = 0;
    std::size_t segmentCount = 0;

    std::uint64_t sequence = 0;

    double timestamp = 0.0;
    double dt = 0.0;

    bool valid = false;

    void clear() noexcept {

        footprintCount = 0;
        segmentCount = 0;

        sequence = 0;
        timestamp = 0.0;
        dt = 0.0;

        valid = false;
    }

private:

    static double cross(
        const FootprintPoint& a,
        const FootprintPoint& b,
        const FootprintPoint& c
    ) noexcept {

        return
            (b.x - a.x) * (c.y - a.y) -
            (b.y - a.y) * (c.x - a.x);
    }

    static bool buildSegment(
        const VehicleFootprint& a,
        const VehicleFootprint& b,
        const VehicleFootprintDimensions& dimensions,
        SweptFootprintSegment& output
    ) noexcept {

        output = {};

        if (!a.valid || !b.valid ||
            b.time <= a.time) {
            return false;
        }

        // Maximum corner distance from chassis origin.

        const double radius = std::hypot(
            std::max(dimensions.front, dimensions.rear),
            std::max(dimensions.left, dimensions.right)
        );

        constexpr double twoPi =
            6.28318530717958647692;

        // Handle heading wrapping around +/- pi.

        const double angle = std::abs(
            std::remainder(
                b.heading - a.heading,
                twoPi
            )
        );

        // Bound rotational interpolation error.
        // Assumes linear position interpolation and
        // shortest-angle heading interpolation.

        const double padding =
            radius * angle * angle / 8.0;

        if (!std::isfinite(padding)) {
            return false;
        }

        auto expanded = dimensions;

        expanded.front += padding;
        expanded.rear  += padding;
        expanded.left  += padding;
        expanded.right += padding;

        const VehicleFootprintGenerator generator(
            expanded
        );

        const auto first = generator.generate(
            a.x, a.y, a.heading, a.time
        );

        const auto second = generator.generate(
            b.x, b.y, b.heading, b.time
        );

        if (!first.valid || !second.valid) {
            return false;
        }

        std::array<FootprintPoint, 8> points{};

        for (std::size_t i = 0; i < 4; ++i) {

            points[i] = first.corners[i];

            points[i + 4] = second.corners[i];
        }

        // Lexicographical ordering.

        std::sort(
            points.begin(),
            points.end(),

            [](const FootprintPoint& lhs,
               const FootprintPoint& rhs) {

                if (lhs.x != rhs.x) {
                    return lhs.x < rhs.x;
                }

                return lhs.y < rhs.y;
            }
        );

        // Andrew's monotone-chain convex hull.

        std::array<FootprintPoint, 16> hull{};

        std::size_t count = 0;

        // Lower hull.

        for (const auto& point : points) {

            while (
                count >= 2 &&
                cross(
                    hull[count - 2],
                    hull[count - 1],
                    point
                ) <= 0.0
            ) {
                --count;
            }

            hull[count++] = point;
        }

        // Upper hull.

        const std::size_t lowerCount = count;

        for (int i = 6; i >= 0; --i) {

            const auto& point =
                points[static_cast<std::size_t>(i)];

            while (
                count > lowerCount &&
                cross(
                    hull[count - 2],
                    hull[count - 1],
                    point
                ) <= 0.0
            ) {
                --count;
            }

            hull[count++] = point;
        }

        // Remove duplicated starting vertex.

        if (count > 0) {
            --count;
        }

        if (count < 3 ||
            count > output.vertices.size()) {
            return false;
        }

        for (std::size_t i = 0; i < count; ++i) {

            output.vertices[i] = hull[i];
        }

        output.vertexCount = count;

        output.startTime = a.time;
        output.endTime = b.time;

        output.rotationPadding = padding;

        output.valid = true;

        return true;
    }

public:

    bool build(
        const MPCPredictionSnapshot& snapshot,
        double simulationTime,
        VehicleFootprintDimensions dimensions = {}
    ) noexcept {

        clear();

        if (!snapshot.isFresh(simulationTime) ||

            !dimensions.isValid() ||

            !std::isfinite(snapshot.dt) ||

            snapshot.dt <= 0.0 ||

            snapshot.stateCount < 2 ||

            snapshot.stateCount > kMaxStates) {

            return false;
        }

        const VehicleFootprintGenerator generator(
            dimensions
        );

        // Generate every predicted footprint.

        for (std::size_t i = 0;
             i < snapshot.stateCount;
             ++i) {

            const auto& state = snapshot.states[i];

            footprints[i] = generator.generate(

                state.x,
                state.y,
                state.heading,
                state.time
            );

            if (!footprints[i].valid) {

                clear();
                return false;
            }
        }

        // Generate swept occupancy for each interval.

        for (std::size_t i = 1;
             i < snapshot.stateCount;
             ++i) {

            if (!buildSegment(

                footprints[i - 1],
                footprints[i],
                dimensions,
                segments[i - 1]

            )) {

                clear();
                return false;
            }
        }

        footprintCount = snapshot.stateCount;

        segmentCount = footprintCount - 1;

        sequence = snapshot.sequence;
        timestamp = snapshot.timestamp;
        dt = snapshot.dt;

        valid = true;

        return true;
    }
};

}  // namespace f1
