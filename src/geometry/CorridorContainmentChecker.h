#pragma once

#include "WorldCorridorSnapshot.h"
#include "ConvexPolygonClipper.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <limits>

namespace f1 {

enum class CorridorContainmentStatus {

    Unknown,
    Contained,
    PartiallyCovered,
    Uncovered
};

struct CorridorTopologyResult {

    std::size_t triangleCount = 0;

    std::size_t pairChecks = 0;

    std::size_t broadPhaseRejections = 0;

    std::size_t exactChecks = 0;

    std::size_t overlappingPairs = 0;

    double processingMs = 0.0;

    bool valid = false;
};

struct CorridorContainmentResult {

    CorridorContainmentStatus status =
        CorridorContainmentStatus::Unknown;

    double polygonArea = 0.0;

    double coveredArea = 0.0;

    double uncoveredArea = 0.0;

    double coverageRatio = 0.0;

    double minimumConfidence = 0.0;

    std::size_t triangleChecks = 0;

    std::size_t exactChecks = 0;

    std::size_t contributingTriangles = 0;

    double processingMs = 0.0;

    bool valid = false;
};

class CorridorContainmentChecker {

    friend class PredictiveCorridorChecker;

private:

    struct Bounds {

        double minX;
        double maxX;

        double minY;
        double maxY;
    };

    using Triangle =
        std::array<FootprintPoint, 3>;

    template<std::size_t N>
    static Bounds getBounds(

        const std::array<FootprintPoint, N>& polygon,

        std::size_t count

    ) noexcept {

        Bounds bounds{

            polygon[0].x, polygon[0].x,

            polygon[0].y, polygon[0].y
        };

        for (std::size_t i = 1; i < count; ++i) {

            bounds.minX =
                std::min(bounds.minX, polygon[i].x);

            bounds.maxX =
                std::max(bounds.maxX, polygon[i].x);

            bounds.minY =
                std::min(bounds.minY, polygon[i].y);

            bounds.maxY =
                std::max(bounds.maxY, polygon[i].y);
        }

        return bounds;
    }

    static bool hasAreaOverlap(

        const Bounds& a,

        const Bounds& b

    ) noexcept {

        return

            a.maxX > b.minX &&

            b.maxX > a.minX &&

            a.maxY > b.minY &&

            b.maxY > a.minY;
    }

    static bool readTriangle(

        const WorldCorridorSnapshot& corridor,

        std::size_t index,

        Triangle& output

    ) noexcept {

        const auto& triangle =
            corridor.triangles[index];

        for (std::size_t j = 0; j < 3; ++j) {

            const auto vertexIndex =
                triangle.indices[j];

            if (vertexIndex >= corridor.vertexCount) {

                return false;
            }

            const auto& vertex =
                corridor.vertices[vertexIndex];

            if (

                !std::isfinite(vertex.x) ||

                !std::isfinite(vertex.y) ||

                !std::isfinite(vertex.z) ||

                !std::isfinite(vertex.confidence) ||

                vertex.confidence < 0.0 ||

                vertex.confidence > 1.0

            ) {

                return false;
            }

            output[j] = {

                vertex.x,

                vertex.y
            };
        }

        return ConvexPolygonCollision::check(

            output, 3,

            output, 3

        ).isValid();
    }

    static bool validSnapshot(

        const WorldCorridorSnapshot& corridor,

        double simulationTime

    ) noexcept {

        return

            corridor.isFresh(simulationTime) &&

            corridor.complete &&

            corridor.vertexCount >= 3 &&

            corridor.vertexCount <=
                corridor.vertices.size() &&

            corridor.triangleCount > 0 &&

            corridor.triangleCount <=
                corridor.triangles.size();
    }

public:

    CorridorTopologyResult validateTopology(

        const WorldCorridorSnapshot& corridor,

        double simulationTime

    ) const noexcept {

        CorridorTopologyResult result{};

        const auto start =
            std::chrono::steady_clock::now();

        auto finish = [&]() noexcept {

            result.processingMs =
                std::chrono::duration<
                    double, std::milli
                >(

                    std::chrono::steady_clock::now() -
                    start

                ).count();

            return result;
        };

        if (!validSnapshot(

                corridor,

                simulationTime

            )) {

            return finish();
        }

        result.triangleCount =
            corridor.triangleCount;

        std::array<
            Triangle,
            WorldCorridorSnapshot::kMaxTriangles
        > triangles{};

        std::array<
            Bounds,
            WorldCorridorSnapshot::kMaxTriangles
        > bounds{};

        // Validate every triangle before
        // considering any containment result.

        for (std::size_t i = 0;
             i < corridor.triangleCount;
             ++i) {

            if (!readTriangle(

                    corridor,

                    i,

                    triangles[i]

                )) {

                return finish();
            }

            bounds[i] = getBounds(

                triangles[i],

                3
            );
        }

        // Reject positive-area triangle overlap.
        // Shared edges and shared vertices
        // are permitted.

        constexpr double overlapTolerance = 1e-10;

        for (std::size_t i = 0;
             i < corridor.triangleCount;
             ++i) {

            for (std::size_t j = i + 1;
                 j < corridor.triangleCount;
                 ++j) {

                ++result.pairChecks;

                if (!hasAreaOverlap(

                        bounds[i],

                        bounds[j]

                    )) {

                    ++result.broadPhaseRejections;

                    continue;
                }

                ++result.exactChecks;

                const auto intersection =
                    ConvexPolygonClipper::clipTriangle(

                        triangles[i],

                        3,

                        triangles[j]
                    );

                if (!intersection.valid) {

                    return finish();
                }

                if (intersection.area >
                    overlapTolerance) {

                    ++result.overlappingPairs;

                    // Fail immediately rather
                    // than double-count geometry.

                    return finish();
                }
            }
        }

        result.valid = true;

        return finish();
    }

    template<std::size_t N>
    CorridorContainmentResult evaluate(

        const std::array<FootprintPoint, N>& polygon,

        std::size_t vertexCount,

        const WorldCorridorSnapshot& corridor,

        double simulationTime

    ) const noexcept {

        const auto start =
            std::chrono::steady_clock::now();

        CorridorContainmentResult result{};

        const auto topology = validateTopology(

            corridor,

            simulationTime
        );

        if (topology.valid) {

            result = evaluateValidated(

                polygon,

                vertexCount,

                corridor,

                simulationTime
            );
        }

        result.processingMs =
            std::chrono::duration<double, std::milli>(

                std::chrono::steady_clock::now() -
                start

            ).count();

        return result;
    }

private:

    template<std::size_t N>
    CorridorContainmentResult evaluateValidated(

        const std::array<FootprintPoint, N>& polygon,

        std::size_t vertexCount,

        const WorldCorridorSnapshot& corridor,

        double simulationTime

    ) const noexcept {

        CorridorContainmentResult result{};

        const auto start =
            std::chrono::steady_clock::now();

        auto finish = [&]() noexcept {

            result.processingMs =
                std::chrono::duration<
                    double, std::milli
                >(

                    std::chrono::steady_clock::now() -
                    start

                ).count();

            return result;
        };

        if (

            vertexCount > 8 ||

            !ConvexPolygonCollision::check(

                polygon, vertexCount,

                polygon, vertexCount

            ).isValid()

        ) {

            return finish();
        }

        // Topology has already been validated
        // by the enclosing assessment.

        if (!validSnapshot(

                corridor,

                simulationTime

            )) {

            return finish();
        }

        result.polygonArea =
            ConvexPolygonClipper::polygonArea(

                polygon,

                vertexCount
            );

        if (

            !std::isfinite(result.polygonArea) ||

            result.polygonArea <= 1e-10

        ) {

            return finish();
        }

        const auto polygonBounds =
            getBounds(polygon, vertexCount);

        result.minimumConfidence = 1.0;

        // Calculate actual intersection area
        // with each overlapping triangle.

        for (std::size_t i = 0;
             i < corridor.triangleCount;
             ++i) {

            ++result.triangleChecks;

            Triangle triangle{};

            if (!readTriangle(

                    corridor,

                    i,

                    triangle

                )) {

                return finish();
            }

            const auto triangleBounds =
                getBounds(triangle, 3);

            if (!hasAreaOverlap(

                    polygonBounds,

                    triangleBounds

                )) {

                continue;
            }

            ++result.exactChecks;

            const auto intersection =
                ConvexPolygonClipper::clipTriangle(

                    polygon,

                    vertexCount,

                    triangle
                );

            if (!intersection.valid) {

                return finish();
            }

            if (intersection.area <= 0.0) {

                continue;
            }

            result.coveredArea +=
                intersection.area;

            ++result.contributingTriangles;

            for (const auto index :
                 corridor.triangles[i].indices) {

                result.minimumConfidence =
                    std::min(

                        result.minimumConfidence,

                        corridor.vertices[index].confidence
                    );
            }
        }

        const double tolerance =

            1e-7 +

            result.polygonArea * 1e-8;

        // Reject excessive summed coverage
        // before any numerical clamping.

        if (

            !std::isfinite(result.coveredArea) ||

            result.coveredArea >
                result.polygonArea + tolerance

        ) {

            return finish();
        }

        result.coveredArea = std::clamp(

            result.coveredArea,

            0.0,

            result.polygonArea
        );

        result.uncoveredArea =

            result.polygonArea -

            result.coveredArea;

        result.coverageRatio =

            result.coveredArea /

            result.polygonArea;

        if (result.contributingTriangles == 0) {

            result.minimumConfidence = 0.0;
        }

        if (result.uncoveredArea <= tolerance) {

            result.status =
                CorridorContainmentStatus::Contained;

        } else if (result.coveredArea <= tolerance) {

            result.status =
                CorridorContainmentStatus::Uncovered;

        } else {

            result.status =
                CorridorContainmentStatus::PartiallyCovered;
        }

        result.valid = true;

        return finish();
    }
};

}  // namespace f1
