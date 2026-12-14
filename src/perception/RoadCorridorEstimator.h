#pragma once

#include <functional>

#include "GroundSurfaceReconstructor.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

struct RoadBoundarySample
{
    float x = 0.0f;

    float leftY = 0.0f;
    float rightY = 0.0f;

    float leftConfidence = 0.0f;
    float rightConfidence = 0.0f;

    std::size_t leftPoints = 0;
    std::size_t rightPoints = 0;

    bool leftObserved = false;
    bool rightObserved = false;

    bool leftValid = false;
    bool rightValid = false;

    bool valid() const
    {
        return leftValid && rightValid;
    }

    float width() const
    {
        return valid()
            ? leftY - rightY
            : 0.0f;
    }

    float centerY() const
    {
        return (leftY + rightY) * 0.5f;
    }
};

struct RoadCorridorStatistics
{
    std::size_t inputPoints = 0;
    std::size_t candidatePoints = 0;

    std::size_t leftObserved = 0;
    std::size_t rightObserved = 0;

    std::size_t pairedSections = 0;
    std::size_t connectedSections = 0;

    std::size_t vertices = 0;
    std::size_t triangles = 0;

    float minWidth = 0.0f;
    float maxWidth = 0.0f;

    float forwardCoverage = 0.0f;

    double processingTimeMs = 0.0;

    bool valid = false;
};

struct RoadCorridorResult
{
    std::vector<RoadBoundarySample> boundaries;

    GroundSurfaceMesh mesh;

    RoadCorridorStatistics statistics;
};

class RoadCorridorEstimator
{
public:

    using PointCloud =
        PointCloudConverter::PointCloud;

    static constexpr float kMinX = -10.0f;
    static constexpr float kMaxX = 60.0f;

    static constexpr float kSectionLength = 2.0f;

    static constexpr int kSections = 35;

    static constexpr float kMaxLateral = 20.0f;
    static constexpr float kMinLateral = 2.5f;

    static constexpr float kMinHeight = 0.15f;
    static constexpr float kMaxHeight = 2.0f;

    static constexpr std::size_t
        kMinBoundaryPoints = 3;

    static constexpr float kMinWidth = 5.0f;
    static constexpr float kMaxWidth = 40.0f;

    static constexpr float kSafetyMargin = 0.5f;

    // Up to two missing sections between
    // observed endpoints: 6 m endpoint spacing.

    static constexpr int kMaxMissingSections = 2;

    static constexpr float kMaxBoundarySlope = 1.0f;

    bool estimate(
        const PointCloud& nonGround,
        const GroundStatistics& ground,
        RoadCorridorResult& output,

        const std::function<void(
            std::vector<RoadBoundarySample>&
        )>& fuseBoundaries = {})
    {
        using Clock =
            std::chrono::steady_clock;

        const auto start = Clock::now();

        output.boundaries.clear();

        output.mesh.vertices.clear();
        output.mesh.indices.clear();

        output.mesh.statistics =
            GroundSurfaceStatistics{};

        output.statistics =
            RoadCorridorStatistics{};

        auto& stats = output.statistics;

        stats.inputPoints = nonGround.size();

        const auto finish = [&]()
        {
            stats.processingTimeMs =
                std::chrono::duration<
                    double, std::milli
                >(Clock::now() - start).count();
        };

        if (!ground.groundDetected ||
            !std::isfinite(ground.planeA) ||
            !std::isfinite(ground.planeB) ||
            !std::isfinite(ground.planeC) ||
            !std::isfinite(ground.planeD) ||
            std::abs(ground.planeC) < 1e-6) {

            finish();

            return false;
        }

        for (auto& bin : bins_) {

            bin.left.clear();
            bin.right.clear();
        }

        // ======================================
        // Stage 1: Extract boundary candidates
        // ======================================

        for (const auto& point : nonGround) {

            if (!std::isfinite(point.x) ||
                !std::isfinite(point.y) ||
                !std::isfinite(point.z)) {

                continue;
            }

            if (point.x < kMinX ||
                point.x >= kMaxX ||
                std::abs(point.y) < kMinLateral ||
                std::abs(point.y) > kMaxLateral) {

                continue;
            }

            const float groundZ =
                planeHeight(
                    point.x,
                    point.y,
                    ground
                );

            const float height =
                point.z - groundZ;

            if (!std::isfinite(height) ||
                height < kMinHeight ||
                height > kMaxHeight) {

                continue;
            }

            const int section =
                static_cast<int>(
                    (point.x - kMinX) /
                    kSectionLength
                );

            if (section < 0 ||
                section >= kSections) {

                continue;
            }

            auto& bin = bins_[section];

            if (point.y > 0.0f) {

                bin.left.push_back(point.y);

            } else {

                bin.right.push_back(point.y);
            }

            ++stats.candidatePoints;
        }

        // ======================================
        // Stage 2: Estimate observed boundaries
        // ======================================

        output.boundaries.resize(kSections);

        for (int i = 0; i < kSections; ++i) {

            auto& sample =
                output.boundaries[i];

            auto& bin = bins_[i];

            sample.x =
                kMinX +
                (i + 0.5f) * kSectionLength;

            sample.leftPoints = bin.left.size();
            sample.rightPoints = bin.right.size();

            sample.leftValid =
                estimateSide(
                    bin.left,
                    sample.leftY,
                    sample.leftConfidence
                );

            sample.rightValid =
                estimateSide(
                    bin.right,
                    sample.rightY,
                    sample.rightConfidence
                );

            sample.leftObserved =
                sample.leftValid;

            sample.rightObserved =
                sample.rightValid;

            if (sample.leftValid) {
                ++stats.leftObserved;
            }

            if (sample.rightValid) {
                ++stats.rightObserved;
            }
        }

        // ======================================
        // Stage 3: Interpolate bounded gaps
        // ======================================

        // F1_TEMPORAL_BOUNDARY_FUSION

        if (fuseBoundaries) {

            fuseBoundaries(
                output.boundaries
            );
        }

        interpolateSide(
            output.boundaries,
            true
        );

        interpolateSide(
            output.boundaries,
            false
        );

        // ======================================
        // Stage 4: Validate paired sections
        // ======================================

        for (auto& sample : output.boundaries) {

            if (!sample.valid()) {
                continue;
            }

            const float width =
                sample.width();

            if (!std::isfinite(width) ||
                width < kMinWidth ||
                width > kMaxWidth) {

                sample.leftValid = false;
                sample.rightValid = false;

                continue;
            }

            if (stats.pairedSections == 0) {

                stats.minWidth = width;
                stats.maxWidth = width;

            } else {

                stats.minWidth =
                    std::min(
                        stats.minWidth,
                        width
                    );

                stats.maxWidth =
                    std::max(
                        stats.maxWidth,
                        width
                    );
            }

            ++stats.pairedSections;
        }

        // ======================================
        // Stage 5: Generate corridor triangles
        // ======================================

        auto& mesh = output.mesh;

        mesh.vertices.reserve(kSections * 2);

        mesh.indices.reserve(
            (kSections - 1) * 6
        );

        std::array<int, kSections> vertexMap;

        vertexMap.fill(-1);

        for (int i = 0; i < kSections; ++i) {

            const auto& sample =
                output.boundaries[i];

            if (!sample.valid()) {
                continue;
            }

            const float left =
                sample.leftY - kSafetyMargin;

            const float right =
                sample.rightY + kSafetyMargin;

            if (left <= right) {
                continue;
            }

            const float leftZ =
                planeHeight(
                    sample.x,
                    left,
                    ground
                );

            const float rightZ =
                planeHeight(
                    sample.x,
                    right,
                    ground
                );

            if (!std::isfinite(leftZ) ||
                !std::isfinite(rightZ)) {

                continue;
            }

            vertexMap[i] =
                static_cast<int>(
                    mesh.vertices.size()
                );

            mesh.vertices.push_back({
                sample.x,
                left,
                leftZ,
                sample.leftConfidence
            });

            mesh.vertices.push_back({
                sample.x,
                right,
                rightZ,
                sample.rightConfidence
            });
        }

        for (int i = 0; i < kSections - 1; ++i) {

            if (vertexMap[i] < 0 ||
                vertexMap[i + 1] < 0) {

                continue;
            }

            const auto& a =
                output.boundaries[i];

            const auto& b =
                output.boundaries[i + 1];

            const float maxDelta =
                kMaxBoundarySlope *
                kSectionLength;

            if (std::abs(
                    b.leftY - a.leftY
                ) > maxDelta ||

                std::abs(
                    b.rightY - a.rightY
                ) > maxDelta) {

                continue;
            }

            const auto v0 =
                static_cast<std::uint32_t>(
                    vertexMap[i]
                );

            const auto v1 =
                static_cast<std::uint32_t>(
                    vertexMap[i + 1]
                );

            mesh.indices.insert(
                mesh.indices.end(),
                {
                    v0,
                    v0 + 1,
                    v1,

                    v0 + 1,
                    v1 + 1,
                    v1
                }
            );

            ++stats.connectedSections;
        }

        // ======================================
        // Stage 6: Forward connected coverage
        // ======================================

        // Measure only sections connected
        // forward from the sensor's vicinity.

        int current = -1;

        for (int i = 0; i < kSections; ++i) {

            if (output.boundaries[i].x >= 0.0f) {

                current = i;
                break;
            }
        }

        if (current >= 0 &&
            vertexMap[current] >= 0) {

            for (int i = current;
                 i < kSections - 1;
                 ++i) {

                if (vertexMap[i] < 0 ||
                    vertexMap[i + 1] < 0) {

                    break;
                }

                const auto& a =
                    output.boundaries[i];

                const auto& b =
                    output.boundaries[i + 1];

                const float maxDelta =
                    kMaxBoundarySlope *
                    kSectionLength;

                if (std::abs(
                        b.leftY - a.leftY
                    ) > maxDelta ||

                    std::abs(
                        b.rightY - a.rightY
                    ) > maxDelta) {

                    break;
                }

                stats.forwardCoverage = b.x;
            }
        }


        // F1_CONNECTED_CORRIDOR_ONLY
        //
        // Keep only the connected component
        // containing the first forward section.
        // Other disconnected strips are not
        // presented as a usable forward corridor.

        if (current >= 0 &&
            vertexMap[current] >= 0 &&
            !mesh.indices.empty()) {

            std::vector<bool> connected(
                mesh.vertices.size(),
                false
            );

            const auto seed =
                static_cast<std::size_t>(
                    vertexMap[current]
                );

            connected[seed] = true;
            connected[seed + 1] = true;

            bool changed = true;

            while (changed) {

                changed = false;

                for (std::size_t i = 0;
                     i < mesh.indices.size();
                     i += 3) {

                    const auto a = mesh.indices[i];
                    const auto b = mesh.indices[i + 1];
                    const auto c = mesh.indices[i + 2];

                    if (connected[a] ||
                        connected[b] ||
                        connected[c]) {

                        if (!connected[a] ||
                            !connected[b] ||
                            !connected[c]) {

                            connected[a] = true;
                            connected[b] = true;
                            connected[c] = true;

                            changed = true;
                        }
                    }
                }
            }

            std::vector<std::uint32_t> filtered;

            filtered.reserve(
                mesh.indices.size()
            );

            for (std::size_t i = 0;
                 i < mesh.indices.size();
                 i += 3) {

                const auto a = mesh.indices[i];
                const auto b = mesh.indices[i + 1];
                const auto c = mesh.indices[i + 2];

                if (connected[a] &&
                    connected[b] &&
                    connected[c]) {

                    filtered.push_back(a);
                    filtered.push_back(b);
                    filtered.push_back(c);
                }
            }

            mesh.indices.swap(filtered);

        } else {

            mesh.indices.clear();
        }

        // Require actual forward connectivity.

        if (stats.forwardCoverage <= 0.0f) {

            mesh.indices.clear();
        }

        stats.connectedSections =
            mesh.indices.size() / 6;

        stats.vertices =
            mesh.vertices.size();

        stats.triangles =
            mesh.indices.size() / 3;

        stats.valid =
            stats.triangles > 0;

        mesh.statistics.vertices =
            stats.vertices;

        mesh.statistics.triangles =
            stats.triangles;

        mesh.statistics.valid =
            stats.valid;

        finish();

        return stats.valid;
    }

private:

    struct SectionBin
    {
        std::vector<float> left;
        std::vector<float> right;
    };

    std::array<SectionBin, kSections> bins_;

    static float planeHeight(
        float x,
        float y,
        const GroundStatistics& ground)
    {
        return static_cast<float>(
            -(ground.planeA * x +
              ground.planeB * y +
              ground.planeD) /
            ground.planeC
        );
    }

    static bool estimateSide(
        std::vector<float>& values,
        float& boundary,
        float& confidence)
    {
        if (values.size() <
            kMinBoundaryPoints) {

            return false;
        }

        // Prefer the nearest supported
        // lateral surface on this side.

        std::sort(
            values.begin(),
            values.end(),
            [](float a, float b) {
                return std::abs(a) <
                       std::abs(b);
            }
        );

        constexpr float tolerance = 0.6f;

        for (std::size_t i = 0;
             i < values.size();
             ++i) {

            std::size_t end = i + 1;

            while (end < values.size() &&
                   std::abs(
                       values[end] - values[i]
                   ) <= tolerance) {

                ++end;
            }

            const std::size_t count =
                end - i;

            if (count <
                kMinBoundaryPoints) {

                continue;
            }

            boundary =
                values[i + count / 2];

            confidence = std::min(
                1.0f,
                static_cast<float>(count) /
                    10.0f
            );

            return true;
        }

        return false;
    }

    static void interpolateSide(
        std::vector<RoadBoundarySample>& samples,
        bool left)
    {
        int previous = -1;

        for (int i = 0; i < kSections; ++i) {

            const bool valid =
                left
                    ? samples[i].leftValid
                    : samples[i].rightValid;

            if (!valid) {
                continue;
            }

            if (previous >= 0) {

                const int gap =
                    i - previous - 1;

                const float a =
                    left
                        ? samples[previous].leftY
                        : samples[previous].rightY;

                const float b =
                    left
                        ? samples[i].leftY
                        : samples[i].rightY;

                const float distance =
                    (i - previous) *
                    kSectionLength;

                if (gap > 0 &&
                    gap <= kMaxMissingSections &&
                    std::abs(b - a) <=
                        kMaxBoundarySlope *
                        distance) {

                    const float confidence =
                        0.5f * std::min(
                            left
                                ? samples[previous]
                                    .leftConfidence
                                : samples[previous]
                                    .rightConfidence,

                            left
                                ? samples[i]
                                    .leftConfidence
                                : samples[i]
                                    .rightConfidence
                        );

                    for (int j = previous + 1;
                         j < i;
                         ++j) {

                        const float alpha =
                            static_cast<float>(
                                j - previous
                            ) /
                            (i - previous);

                        const float value =
                            a + alpha * (b - a);

                        if (left) {

                            samples[j].leftY =
                                value;

                            samples[j]
                                .leftConfidence =
                                    confidence;

                            samples[j].leftValid =
                                true;

                        } else {

                            samples[j].rightY =
                                value;

                            samples[j]
                                .rightConfidence =
                                    confidence;

                            samples[j].rightValid =
                                true;
                        }
                    }
                }
            }

            previous = i;
        }
    }
};
