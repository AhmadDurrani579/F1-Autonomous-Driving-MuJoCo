#pragma once

#include "VehicleFootprint.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace f1 {

struct ObstaclePoint3D {

    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    bool isFinite() const noexcept {

        return std::isfinite(x) &&
               std::isfinite(y) &&
               std::isfinite(z);
    }
};

struct LocalObstacleBounds {

    std::uint32_t id = 0;

    ObstaclePoint3D minimum{};
    ObstaclePoint3D maximum{};

    std::size_t pointCount = 0;
    bool extendedFragment = false;

    bool isValid() const noexcept {

        return minimum.isFinite() &&
               maximum.isFinite() &&

               minimum.x <= maximum.x &&
               minimum.y <= maximum.y &&
               minimum.z <= maximum.z &&

               pointCount > 0;
    }
};

struct ObstacleScanPose {

    std::array<double, 3> position{};

    // Row-major rotation matrix.
    // LiDAR coordinates -> world coordinates.

    std::array<double, 9> rotation{
        1.0, 0.0, 0.0,
        0.0, 1.0, 0.0,
        0.0, 0.0, 1.0
    };

    double timestamp = 0.0;

    std::uint64_t sequence = 0;

    bool valid = false;

    bool isValid() const noexcept {

        if (!valid ||
            sequence == 0 ||
            !std::isfinite(timestamp)) {
            return false;
        }

        for (double value : position) {
            if (!std::isfinite(value)) {
                return false;
            }
        }

        for (double value : rotation) {
            if (!std::isfinite(value)) {
                return false;
            }
        }

        // Verify rotation orthonormality.

        constexpr double tolerance = 1e-5;

        for (std::size_t i = 0; i < 3; ++i) {

            for (std::size_t j = 0; j < 3; ++j) {

                double dot = 0.0;

                for (std::size_t k = 0; k < 3; ++k) {

                    dot += rotation[i * 3 + k] *
                           rotation[j * 3 + k];
                }

                const double expected =
                    i == j ? 1.0 : 0.0;

                if (std::abs(dot - expected) >
                    tolerance) {
                    return false;
                }
            }
        }

        const auto& R = rotation;

        const double determinant =

            R[0] * (R[4] * R[8] - R[5] * R[7]) -
            R[1] * (R[3] * R[8] - R[5] * R[6]) +
            R[2] * (R[3] * R[7] - R[4] * R[6]);

        return std::abs(determinant - 1.0) <=
               tolerance;
    }
};

struct WorldObstacleGeometry {

    static constexpr std::size_t kMaxVertices = 8;

    std::uint32_t id = 0;

    std::uint64_t scanSequence = 0;

    double timestamp = 0.0;

    std::size_t pointCount = 0;

    std::array<
        ObstaclePoint3D,
        8
    > worldCorners{};

    bool extendedFragment = false;

    // Counterclockwise polygon in world XY.

    std::array<
        FootprintPoint,
        kMaxVertices
    > polygon{};

    std::size_t vertexCount = 0;

    double minX = 0.0;
    double maxX = 0.0;

    double minY = 0.0;
    double maxY = 0.0;

    double minZ = 0.0;
    double maxZ = 0.0;

    bool valid = false;

    bool isFresh(
        double simulationTime,
        double maxAge = 0.15
    ) const noexcept {

        const double age =
            simulationTime - timestamp;

        return valid &&

               std::isfinite(age) &&

               std::isfinite(maxAge) &&

               maxAge >= 0.0 &&

               age >= -1e-9 &&

               age <= maxAge;
    }
};

class WorldObstacleGenerator {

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

    static ObstaclePoint3D transform(

        const ObstaclePoint3D& point,
        const ObstacleScanPose& pose

    ) noexcept {

        const auto& R = pose.rotation;
        const auto& T = pose.position;

        return {

            R[0] * point.x +
            R[1] * point.y +
            R[2] * point.z + T[0],

            R[3] * point.x +
            R[4] * point.y +
            R[5] * point.z + T[1],

            R[6] * point.x +
            R[7] * point.y +
            R[8] * point.z + T[2]
        };
    }

    static void ensureThickness(

        double& minimum,
        double& maximum,

        double minimumThickness

    ) noexcept {

        if (maximum - minimum <
            minimumThickness) {

            const double center =
                minimum +
                0.5 * (maximum - minimum);

            minimum =
                center - minimumThickness * 0.5;

            maximum =
                center + minimumThickness * 0.5;
        }
    }

public:

    WorldObstacleGeometry generate(

        const LocalObstacleBounds& bounds,

        const ObstacleScanPose& pose,

        double scanTimestamp,

        std::uint64_t scanSequence

    ) const noexcept {

        WorldObstacleGeometry result{};

        // Never combine a cluster from one scan
        // with a pose from another scan.

        if (!bounds.isValid() ||
            !pose.isValid() ||

            scanSequence == 0 ||
            scanSequence != pose.sequence ||

            !std::isfinite(scanTimestamp) ||

            std::abs(
                scanTimestamp - pose.timestamp
            ) > 1e-9) {

            return result;
        }

        auto lo = bounds.minimum;
        auto hi = bounds.maximum;

        // Prevent degenerate polygons from thin
        // barriers, posts and sparse clusters.
        //
        // Minimum extent: 5 cm in each local axis.
        // This is geometry regularization,
        // not an obstacle uncertainty margin.

        constexpr double minimumThickness = 0.05;

        ensureThickness(
            lo.x, hi.x, minimumThickness
        );

        ensureThickness(
            lo.y, hi.y, minimumThickness
        );

        ensureThickness(
            lo.z, hi.z, minimumThickness
        );

        const std::array<ObstaclePoint3D, 8>
            localCorners{{

                {lo.x, lo.y, lo.z},
                {hi.x, lo.y, lo.z},
                {hi.x, hi.y, lo.z},
                {lo.x, hi.y, lo.z},

                {lo.x, lo.y, hi.z},
                {hi.x, lo.y, hi.z},
                {hi.x, hi.y, hi.z},
                {lo.x, hi.y, hi.z}
            }};

        const double infinity =
            std::numeric_limits<double>::infinity();

        result.minX = infinity;
        result.minY = infinity;
        result.minZ = infinity;

        result.maxX = -infinity;
        result.maxY = -infinity;
        result.maxZ = -infinity;

        std::array<FootprintPoint, 8> projected{};

        // Transform every corner, including
        // the top corners of tilted obstacles.

        for (std::size_t i = 0; i < 8; ++i) {

            const auto world = transform(

                localCorners[i],

                pose
            );

            if (!world.isFinite()) {
                return WorldObstacleGeometry{};
            }

            result.worldCorners[i] = world;

            projected[i] = {
                world.x,
                world.y
            };

            result.minX =
                std::min(result.minX, world.x);

            result.maxX =
                std::max(result.maxX, world.x);

            result.minY =
                std::min(result.minY, world.y);

            result.maxY =
                std::max(result.maxY, world.y);

            result.minZ =
                std::min(result.minZ, world.z);

            result.maxZ =
                std::max(result.maxZ, world.z);
        }

        // Construct a convex hull using
        // Andrew's monotone-chain algorithm.

        std::sort(

            projected.begin(),
            projected.end(),

            [](const FootprintPoint& a,
               const FootprintPoint& b) {

                if (a.x != b.x) {
                    return a.x < b.x;
                }

                return a.y < b.y;
            }
        );

        std::array<FootprintPoint, 16> hull{};

        std::size_t count = 0;

        for (const auto& point : projected) {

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

        const std::size_t lowerCount = count;

        for (int i = 6; i >= 0; --i) {

            const auto& point =
                projected[static_cast<std::size_t>(i)];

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

        if (count > 0) {
            --count;
        }

        if (count < 3 ||
            count > result.polygon.size()) {

            return WorldObstacleGeometry{};
        }

        // Reject numerically degenerate hulls.

        double twiceArea = 0.0;

        for (std::size_t i = 1;
             i + 1 < count;
             ++i) {

            twiceArea += cross(

                hull[0],
                hull[i],
                hull[i + 1]
            );
        }

        if (!std::isfinite(twiceArea) ||
            twiceArea <= 1e-12) {

            return WorldObstacleGeometry{};
        }

        for (std::size_t i = 0; i < count; ++i) {

            result.polygon[i] = hull[i];
        }

        result.vertexCount = count;

        result.id = bounds.id;

        result.pointCount = bounds.pointCount;
        result.extendedFragment = bounds.extendedFragment;

        result.scanSequence = scanSequence;

        result.timestamp = scanTimestamp;

        result.valid = true;

        return result;
    }
};

}  // namespace f1
