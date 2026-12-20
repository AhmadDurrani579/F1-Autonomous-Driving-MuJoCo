#pragma once

#include "LiDARVisualizer.h"
#include "../controllers/MPCPredictionSnapshot.h"
#include "../geometry/MPCFootprintPrediction.h"

#include <array>
#include <cmath>
#include <cstddef>

struct MPCPredictionGeometry
{
    static constexpr std::size_t
        kVertexCapacity = 4096;

    std::array<
        LiDARRenderPoint,
        kVertexCapacity
    > vertices{};

    std::size_t vertexCount = 0;

    // F1_MPC_FOOTPRINT_GPU

    std::size_t footprintCount = 0;
    std::size_t sweptSegmentCount = 0;
    std::size_t footprintLineCount = 0;
    std::size_t sweptLineCount = 0;

    std::uint64_t sequence = 0;

    double timestamp = 0.0;

    bool valid = false;

    void clear() noexcept
    {
        vertexCount = 0;

        footprintCount = 0;
        sweptSegmentCount = 0;
        footprintLineCount = 0;
        sweptLineCount = 0;

        sequence = 0;
        timestamp = 0.0;
        valid = false;
    }

    bool build(
        const MPCPredictionSnapshot& snapshot,
        double simulationTime,
        double groundZ = 0.0,
        bool showFootprints = false
    ) noexcept
    {
        clear();

        if (!snapshot.isFresh(simulationTime) ||

            snapshot.stateCount < 2 ||

            snapshot.stateCount >
                snapshot.states.size() ||

            snapshot.referenceCount >
                snapshot.references.size() ||

            !std::isfinite(groundZ)) {

            return false;
        }

        constexpr std::array<float, 4>
            predictionColor{
                0.05f, 0.90f, 1.0f, 1.0f
            };

        constexpr std::array<float, 4>
            referenceColor{
                1.0f, 0.85f, 0.05f, 1.0f
            };

        const double predictionZ =
            groundZ + 0.12;

        const double referenceZ =
            groundZ + 0.08;

        const double markerZ =
            groundZ + 0.14;

        auto addLine = [&](

            double x0, double y0,

            double x1, double y1,

            double z,

            const std::array<float, 4>& color

        ) noexcept -> bool {

            if (vertexCount + 2 >
                    kVertexCapacity ||

                !std::isfinite(x0) ||

                !std::isfinite(y0) ||

                !std::isfinite(x1) ||

                !std::isfinite(y1) ||

                !std::isfinite(z)) {

                return false;
            }

            LiDARRenderPoint a{};
            LiDARRenderPoint b{};

            a.x = static_cast<float>(x0);
            a.y = static_cast<float>(y0);
            a.z = static_cast<float>(z);

            b.x = static_cast<float>(x1);
            b.y = static_cast<float>(y1);
            b.z = static_cast<float>(z);

            if (!std::isfinite(a.x) ||
                !std::isfinite(a.y) ||
                !std::isfinite(a.z) ||
                !std::isfinite(b.x) ||
                !std::isfinite(b.y) ||
                !std::isfinite(b.z)) {

                return false;
            }

            a.color = color;
            b.color = color;

            vertices[vertexCount++] = a;
            vertices[vertexCount++] = b;

            return true;
        };

        // Actual optimized MPC trajectory.

        for (std::size_t i = 1;
             i < snapshot.stateCount;
             ++i) {

            const auto& a =
                snapshot.states[i - 1];

            const auto& b =
                snapshot.states[i];

            if (!addLine(
                    a.x, a.y,
                    b.x, b.y,
                    predictionZ,
                    predictionColor)) {

                clear();
                return false;
            }
        }

        // Cross marker at each predicted state.

        constexpr double markerSize = 0.22;

        for (std::size_t i = 0;
             i < snapshot.stateCount;
             ++i) {

            const auto& p =
                snapshot.states[i];

            if (!addLine(

                    p.x - markerSize, p.y,

                    p.x + markerSize, p.y,

                    markerZ,
                    predictionColor

                ) ||

                !addLine(

                    p.x, p.y - markerSize,

                    p.x, p.y + markerSize,

                    markerZ,
                    predictionColor

                )) {

                clear();
                return false;
            }
        }

        // Yellow reference trajectory.
        // Dashed segments between exact reference nodes.

        for (std::size_t i = 1;
             i < snapshot.referenceCount;
             ++i) {

            const auto& a =
                snapshot.references[i - 1];

            const auto& b =
                snapshot.references[i];

            constexpr double dashFraction = 0.55;

            const double x =
                a.x + dashFraction * (b.x - a.x);

            const double y =
                a.y + dashFraction * (b.y - a.y);

            if (!addLine(

                    a.x, a.y,

                    x, y,

                    referenceZ,

                    referenceColor)) {

                clear();
                return false;
            }
        }


        // F1_MPC_FOOTPRINT_GPU
        //
        // Build vehicle occupancy from the actual
        // optimized MPC prediction states.

        if (showFootprints) {

            f1::MPCFootprintPrediction occupancy;

            if (!occupancy.build(
                    snapshot,
                    simulationTime)) {

                clear();
                return false;
            }

            constexpr std::array<float, 4>
                footprintColor{
                    0.76f, 0.35f, 1.0f, 1.0f
                };

            constexpr std::array<float, 4>
                currentColor{
                    1.0f, 1.0f, 1.0f, 1.0f
                };

            constexpr std::array<float, 4>
                sweptColor{
                    1.0f, 0.48f, 0.08f, 1.0f
                };

            const double footprintZ =
                groundZ + 0.18;

            const double sweptZ =
                groundZ + 0.16;

            // Draw individual future vehicle poses.

            for (std::size_t i = 0;
                 i < occupancy.footprintCount;
                 ++i) {

                const auto& footprint =
                    occupancy.footprints[i];

                const auto& color =
                    i == 0
                        ? currentColor
                        : footprintColor;

                for (std::size_t j = 0;
                     j < footprint.corners.size();
                     ++j) {

                    const auto& a =
                        footprint.corners[j];

                    const auto& b =
                        footprint.corners[
                            (j + 1) %
                            footprint.corners.size()
                        ];

                    if (!addLine(

                            a.x, a.y,
                            b.x, b.y,

                            footprintZ,
                            color)) {

                        clear();
                        return false;
                    }

                    ++footprintLineCount;
                }
            }

            // Draw convex swept occupancy polygons.

            for (std::size_t i = 0;
                 i < occupancy.segmentCount;
                 ++i) {

                const auto& segment =
                    occupancy.segments[i];

                if (!segment.valid ||
                    segment.vertexCount < 3 ||
                    segment.vertexCount >
                        segment.vertices.size()) {

                    clear();
                    return false;
                }

                for (std::size_t j = 0;
                     j < segment.vertexCount;
                     ++j) {

                    const auto& a =
                        segment.vertices[j];

                    const auto& b =
                        segment.vertices[
                            (j + 1) %
                            segment.vertexCount
                        ];

                    if (!addLine(

                            a.x, a.y,
                            b.x, b.y,

                            sweptZ,
                            sweptColor)) {

                        clear();
                        return false;
                    }

                    ++sweptLineCount;
                }
            }

            footprintCount =
                occupancy.footprintCount;

            sweptSegmentCount =
                occupancy.segmentCount;
        }

        sequence = snapshot.sequence;

        timestamp = snapshot.timestamp;

        valid = vertexCount > 0;

        return valid;
    }
};
