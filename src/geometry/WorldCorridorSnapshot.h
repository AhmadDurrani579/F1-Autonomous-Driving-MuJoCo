#pragma once

#include "WorldObstacleGeometry.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace f1 {

struct WorldCorridorVertex {

    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    double confidence = 0.0;
};

struct WorldCorridorTriangle {

    std::array<std::uint32_t, 3> indices{};

    double area = 0.0;

    double minX = 0.0;
    double maxX = 0.0;

    double minY = 0.0;
    double maxY = 0.0;

    double confidence = 0.0;
};

struct WorldCorridorSnapshot {

    static constexpr std::size_t kMaxVertices = 2048;

    static constexpr std::size_t kMaxTriangles = 4096;

    std::array<
        WorldCorridorVertex,
        kMaxVertices
    > vertices{};

    std::array<
        WorldCorridorTriangle,
        kMaxTriangles
    > triangles{};

    std::size_t vertexCount = 0;
    std::size_t triangleCount = 0;

    std::uint64_t scanSequence = 0;

    double timestamp = 0.0;

    double totalTriangleArea = 0.0;

    double minimumConfidence = 0.0;

    double processingMs = 0.0;

    bool valid = false;
    bool complete = false;

    void clear() noexcept {

        vertexCount = 0;
        triangleCount = 0;

        scanSequence = 0;
        timestamp = 0.0;

        totalTriangleArea = 0.0;
        minimumConfidence = 0.0;

        processingMs = 0.0;

        valid = false;
        complete = false;
    }

    bool isFresh(

        double simulationTime,

        double maxAge = 0.15

    ) const noexcept {

        const double age =
            simulationTime - timestamp;

        return

            valid &&

            scanSequence != 0 &&

            std::isfinite(age) &&

            std::isfinite(maxAge) &&

            maxAge >= 0.0 &&

            age >= -1e-9 &&

            age <= maxAge;
    }
};

class WorldCorridorAdapter {

public:

    template<typename Mesh>
    bool build(

        const Mesh& mesh,

        const ObstacleScanPose& pose,

        double scanTimestamp,

        std::uint64_t scanSequence,

        bool perceptionValid,

        WorldCorridorSnapshot& output

    ) const noexcept {

        output.clear();

        const auto start =
            std::chrono::steady_clock::now();

        auto reject = [&]() noexcept {

            output.clear();

            return false;
        };

        // ==========================================
        // Validate source mesh and captured pose.
        // ==========================================

        if (

            !perceptionValid ||

            !mesh.statistics.valid ||

            !pose.isValid() ||

            scanSequence == 0 ||

            scanSequence != pose.sequence ||

            !std::isfinite(scanTimestamp) ||

            std::abs(

                scanTimestamp - pose.timestamp

            ) > 1e-9 ||

            mesh.vertices.size() < 3 ||

            mesh.indices.size() < 3 ||

            mesh.indices.size() % 3 != 0 ||

            mesh.vertices.size() >
                output.vertices.size() ||

            mesh.indices.size() / 3 >
                output.triangles.size()

        ) {

            return reject();
        }

        output.timestamp = scanTimestamp;

        output.scanSequence = scanSequence;

        output.minimumConfidence = 1.0;

        const auto& R = pose.rotation;

        const auto& T = pose.position;

        // ==========================================
        // Transform original corridor vertices.
        // ==========================================

        for (const auto& source : mesh.vertices) {

            const double x = source.x;
            const double y = source.y;
            const double z = source.z;

            const double confidence =
                source.confidence;

            if (

                !std::isfinite(x) ||

                !std::isfinite(y) ||

                !std::isfinite(z) ||

                !std::isfinite(confidence) ||

                confidence < 0.0 ||

                confidence > 1.0

            ) {

                return reject();
            }

            WorldCorridorVertex world{};

            world.x =

                R[0] * x +

                R[1] * y +

                R[2] * z + T[0];

            world.y =

                R[3] * x +

                R[4] * y +

                R[5] * z + T[1];

            world.z =

                R[6] * x +

                R[7] * y +

                R[8] * z + T[2];

            world.confidence = confidence;

            if (

                !std::isfinite(world.x) ||

                !std::isfinite(world.y) ||

                !std::isfinite(world.z)

            ) {

                return reject();
            }

            output.minimumConfidence =
                std::min(

                    output.minimumConfidence,

                    confidence
                );

            output.vertices[
                output.vertexCount++
            ] = world;
        }

        // ==========================================
        // Construct world-coordinate triangles.
        // ==========================================

        for (std::size_t i = 0;
             i < mesh.indices.size();
             i += 3) {

            std::size_t ia =
                mesh.indices[i];

            std::size_t ib =
                mesh.indices[i + 1];

            std::size_t ic =
                mesh.indices[i + 2];

            if (

                ia >= output.vertexCount ||

                ib >= output.vertexCount ||

                ic >= output.vertexCount ||

                ia == ib ||

                ib == ic ||

                ia == ic

            ) {

                return reject();
            }

            const auto& a =
                output.vertices[ia];

            const auto& b =
                output.vertices[ib];

            const auto& c =
                output.vertices[ic];

            const double twiceArea =

                (b.x - a.x) * (c.y - a.y) -

                (b.y - a.y) * (c.x - a.x);

            if (

                !std::isfinite(twiceArea) ||

                std::abs(twiceArea) <= 1e-8

            ) {

                return reject();
            }

            WorldCorridorTriangle triangle{};

            // Normalize to counterclockwise winding.

            if (twiceArea < 0.0) {

                std::swap(ib, ic);
            }

            triangle.indices = {

                static_cast<std::uint32_t>(ia),

                static_cast<std::uint32_t>(ib),

                static_cast<std::uint32_t>(ic)
            };

            triangle.area =
                std::abs(twiceArea) * 0.5;

            triangle.minX =
                std::min({a.x, b.x, c.x});

            triangle.maxX =
                std::max({a.x, b.x, c.x});

            triangle.minY =
                std::min({a.y, b.y, c.y});

            triangle.maxY =
                std::max({a.y, b.y, c.y});

            triangle.confidence =
                std::min({

                    a.confidence,

                    b.confidence,

                    c.confidence
                });

            output.totalTriangleArea +=
                triangle.area;

            if (!std::isfinite(
                    output.totalTriangleArea
                )) {

                return reject();
            }

            output.triangles[
                output.triangleCount++
            ] = triangle;
        }

        output.valid = true;

        // Complete conversion of the source mesh.
        // This does NOT establish full road coverage
        // or non-overlapping triangle topology.

        output.complete = true;

        output.processingMs =
            std::chrono::duration<
                double,
                std::milli
            >(

                std::chrono::steady_clock::now() -
                start

            ).count();

        return true;
    }
};

}  // namespace f1
