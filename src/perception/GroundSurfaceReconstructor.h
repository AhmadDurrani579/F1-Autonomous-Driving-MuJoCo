#pragma once

#include "GroundSegmenter.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <vector>

struct GroundSurfaceVertex
{
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;

    // 1.0 = directly supported.
    // Lower values = interpolated.
    float confidence = 0.0f;
};

struct GroundSurfaceStatistics
{
    std::size_t inputPoints = 0;
    std::size_t observedCells = 0;
    std::size_t interpolatedCells = 0;
    std::size_t unknownCells = 0;

    std::size_t vertices = 0;
    std::size_t triangles = 0;

    double processingTimeMs = 0.0;

    bool valid = false;
};

struct GroundSurfaceMesh
{
    std::vector<GroundSurfaceVertex> vertices;
    std::vector<std::uint32_t> indices;

    GroundSurfaceStatistics statistics;
};

class GroundSurfaceReconstructor
{
public:

    static constexpr float kResolution = 0.5f;

    static constexpr float kMinX = -20.0f;
    static constexpr float kMaxX = 60.0f;

    static constexpr float kMinY = -20.0f;
    static constexpr float kMaxY = 20.0f;

    static constexpr int kGridX = 160;
    static constexpr int kGridY = 80;

    static constexpr int kCellCount =
        kGridX * kGridY;

    using PointCloud =
        PointCloudConverter::PointCloud;

    bool reconstruct(
        const PointCloud& groundCloud,
        const GroundStatistics& ground,
        GroundSurfaceMesh& output)
    {
        using Clock =
            std::chrono::steady_clock;

        const auto start = Clock::now();

        output.vertices.clear();
        output.indices.clear();

        output.statistics =
            GroundSurfaceStatistics{};

        auto& stats = output.statistics;

        stats.inputPoints = groundCloud.size();

        // Reject invalid ground estimates.

        if (!ground.groundDetected ||
            groundCloud.empty() ||
            !std::isfinite(ground.planeA) ||
            !std::isfinite(ground.planeB) ||
            !std::isfinite(ground.planeC) ||
            !std::isfinite(ground.planeD) ||
            std::abs(ground.planeC) < 1e-6) {

            return false;
        }

        observed_.assign(kCellCount, 0);
        confidence_.assign(kCellCount, 0.0f);
        vertexMap_.assign(kCellCount, -1);

        // ======================================
        // Stage 1: Populate observed ground cells
        // ======================================

        for (const auto& point : groundCloud) {

            if (!std::isfinite(point.x) ||
                !std::isfinite(point.y) ||
                !std::isfinite(point.z)) {

                continue;
            }

            if (point.x < kMinX ||
                point.x >= kMaxX ||
                point.y < kMinY ||
                point.y >= kMaxY) {

                continue;
            }

            const int ix = static_cast<int>(
                (point.x - kMinX) /
                kResolution
            );

            const int iy = static_cast<int>(
                (point.y - kMinY) /
                kResolution
            );

            if (!inside(ix, iy)) {
                continue;
            }

            observed_[index(ix, iy)] = 1;
        }

        for (auto observed : observed_) {

            if (observed) {
                ++stats.observedCells;
            }
        }

        if (stats.observedCells == 0) {
            return false;
        }

        // ======================================
        // Stage 2: Limited gap interpolation
        // ======================================
        //
        // Require observed support on opposite
        // sides of an unknown cell.
        //
        // Interpolated cells cannot recursively
        // generate additional support.

        for (int x = 0; x < kGridX; ++x) {

            for (int y = 0; y < kGridY; ++y) {

                const int id = index(x, y);

                if (observed_[id]) {

                    confidence_[id] = 1.0f;
                    continue;
                }

                bool supported = false;

                for (int distance = 1;
                     distance <= 2;
                     ++distance) {

                    const bool alongX =
                        observed(x - distance, y) &&
                        observed(x + distance, y);

                    const bool alongY =
                        observed(x, y - distance) &&
                        observed(x, y + distance);

                    const bool diagonal1 =
                        observed(x - distance,
                                 y - distance) &&
                        observed(x + distance,
                                 y + distance);

                    const bool diagonal2 =
                        observed(x - distance,
                                 y + distance) &&
                        observed(x + distance,
                                 y - distance);

                    if (alongX || alongY ||
                        (distance == 1 &&
                         (diagonal1 || diagonal2))) {

                        confidence_[id] =
                            distance == 1
                                ? 0.75f
                                : 0.50f;

                        supported = true;
                        break;
                    }
                }

                if (supported) {
                    ++stats.interpolatedCells;
                } else {
                    ++stats.unknownCells;
                }
            }
        }

        // ======================================
        // Stage 3: Generate surface vertices
        // ======================================

        output.vertices.reserve(kCellCount);

        for (int x = 0; x < kGridX; ++x) {

            for (int y = 0; y < kGridY; ++y) {

                const int id = index(x, y);

                if (confidence_[id] <= 0.0f) {
                    continue;
                }

                GroundSurfaceVertex vertex;

                vertex.x =
                    kMinX +
                    (x + 0.5f) * kResolution;

                vertex.y =
                    kMinY +
                    (y + 0.5f) * kResolution;

                vertex.z = static_cast<float>(
                    -(ground.planeA * vertex.x +
                      ground.planeB * vertex.y +
                      ground.planeD) /
                    ground.planeC
                );

                vertex.confidence =
                    confidence_[id];

                if (!std::isfinite(vertex.z)) {
                    continue;
                }

                vertexMap_[id] =
                    static_cast<int>(
                        output.vertices.size()
                    );

                output.vertices.push_back(
                    vertex
                );
            }
        }

        // ======================================
        // Stage 4: Triangulate supported cells
        // ======================================

        output.indices.reserve(
            (kGridX - 1) *
            (kGridY - 1) * 6
        );

        const auto addTriangle =
            [&](int a, int b, int c)
        {
            if (a < 0 || b < 0 || c < 0) {
                return;
            }

            // Require at least one directly
            // observed vertex per triangle.

            if (output.vertices[a].confidence
                    < 1.0f &&
                output.vertices[b].confidence
                    < 1.0f &&
                output.vertices[c].confidence
                    < 1.0f) {

                return;
            }

            output.indices.push_back(
                static_cast<std::uint32_t>(a)
            );

            output.indices.push_back(
                static_cast<std::uint32_t>(b)
            );

            output.indices.push_back(
                static_cast<std::uint32_t>(c)
            );
        };

        for (int x = 0; x < kGridX - 1; ++x) {

            for (int y = 0; y < kGridY - 1; ++y) {

                const int a =
                    vertexMap_[index(x, y)];

                const int b =
                    vertexMap_[index(x + 1, y)];

                const int c =
                    vertexMap_[index(x + 1, y + 1)];

                const int d =
                    vertexMap_[index(x, y + 1)];

                addTriangle(a, b, c);
                addTriangle(a, c, d);
            }
        }

        // ======================================
        // Stage 5: Final statistics
        // ======================================

        stats.vertices =
            output.vertices.size();

        stats.triangles =
            output.indices.size() / 3;

        stats.processingTimeMs =
            std::chrono::duration<
                double, std::milli>(
                    Clock::now() - start
                ).count();

        stats.valid =
            stats.triangles > 0;

        return stats.valid;
    }

private:

    std::vector<std::uint8_t> observed_;
    std::vector<float> confidence_;
    std::vector<int> vertexMap_;

    static bool inside(int x, int y)
    {
        return x >= 0 &&
               x < kGridX &&
               y >= 0 &&
               y < kGridY;
    }

    static int index(int x, int y)
    {
        return x * kGridY + y;
    }

    bool observed(int x, int y) const
    {
        return inside(x, y) &&
               observed_[index(x, y)] != 0;
    }
};
