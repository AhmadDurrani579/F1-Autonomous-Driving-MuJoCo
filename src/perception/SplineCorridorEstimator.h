#pragma once

#include "BoundarySplineFitter.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

struct SplineCorridorSection
{
    double s = 0.0;

    double centerX = 0.0;
    double centerY = 0.0;

    double leftX = 0.0;
    double leftY = 0.0;

    double rightX = 0.0;
    double rightY = 0.0;

    double heading = 0.0;
    double width = 0.0;

    float confidence = 0.0f;
};

struct SplineCorridorResult
{
    SpatialBoundaryResult traces;

    BoundarySplineResult leftSpline;
    BoundarySplineResult rightSpline;

    std::vector<SplineCorridorSection> sections;

    GroundSurfaceMesh mesh;

    double forwardCoverage = 0.0;

    double minWidth = 0.0;
    double maxWidth = 0.0;

    double tracingTimeMs = 0.0;
    double fittingTimeMs = 0.0;
    double pairingTimeMs = 0.0;
    double processingTimeMs = 0.0;

    bool valid = false;

    const char* stopReason = "NOT_STARTED";
};

class SplineCorridorEstimator
{
public:

    using PointCloud =
        PointCloudConverter::PointCloud;

    using Clock =
        std::chrono::steady_clock;

    static constexpr double kSectionSpacing = 2.0;
    static constexpr double kMinWidth = 5.0;
    static constexpr double kMaxWidth = 40.0;

    static constexpr double kWidthTolerance = 0.15;

    static constexpr double kSafetyMargin = 0.5;

    static constexpr double kMaxCoverage = 60.0;

    static constexpr std::size_t kMaxSections = 31;

    static constexpr double kPi =
        3.14159265358979323846;

    bool estimate(
        const PointCloud& cloud,
        const GroundStatistics& ground,
        SplineCorridorResult& output)
    {
        const auto start = Clock::now();

        output = SplineCorridorResult{};

        const auto finish = [&]() {

            output.processingTimeMs =
                elapsed(start);

            return output.valid;
        };

        // ==================================
        // 1. Independently trace boundaries
        // ==================================

        auto stage = Clock::now();

        const bool traced =
            tracer_.trace(
                cloud,
                ground,
                output.traces
            );

        output.tracingTimeMs =
            elapsed(stage);

        if (!traced) {

            output.stopReason =
                "BOUNDARY_TRACE_FAILED";

            return finish();
        }

        // ==================================
        // 2. Fit both boundary splines
        // ==================================

        stage = Clock::now();

        const bool leftValid =
            fitter_.fit(
                output.traces.left,
                output.leftSpline
            );

        const bool rightValid =
            fitter_.fit(
                output.traces.right,
                output.rightSpline
            );

        output.fittingTimeMs =
            elapsed(stage);

        if (!leftValid || !rightValid) {

            output.stopReason =
                "SPLINE_FIT_FAILED";

            return finish();
        }

        // ==================================
        // 3. Pair boundary geometry
        // ==================================

        stage = Clock::now();

        pairBoundaries(output);

        output.pairingTimeMs =
            elapsed(stage);

        if (output.sections.size() < 2) {

            output.stopReason =
                "INSUFFICIENT_PAIRED_SECTIONS";

            return finish();
        }

        // ==================================
        // 4. Generate solid corridor mesh
        // ==================================

        buildMesh(ground, output);

        return finish();
    }

private:

    SpatialBoundaryTracer tracer_;
    BoundarySplineFitter fitter_;

    static double elapsed(
        Clock::time_point start)
    {
        return std::chrono::duration<
            double, std::milli
        >(
            Clock::now() - start
        ).count();
    }

    static double normalizeAngle(double angle)
    {
        return std::remainder(
            angle,
            2.0 * kPi
        );
    }

    static double planeHeight(
        double x,
        double y,
        const GroundStatistics& ground)
    {
        return -(

            ground.planeA * x +
            ground.planeB * y +
            ground.planeD

        ) / ground.planeC;
    }

    // ======================================
    // Boundary pairing
    // ======================================

    void pairBoundaries(
        SplineCorridorResult& output) const
    {
        const auto& left =
            output.leftSpline.samples;

        const auto& right =
            output.rightSpline.samples;

        std::size_t rightStart = 0;

        double previousWidth = 0.0;

        output.stopReason =
            "BOUNDARY_END";

        constexpr double maxTangentDifference =
            45.0 * kPi / 180.0;

        constexpr double maxNormalError =
            25.0 * kPi / 180.0;

        for (const auto& l : left) {

            if (output.sections.size() >=
                kMaxSections) {

                output.stopReason =
                    "SECTION_LIMIT";

                break;
            }

            std::size_t bestIndex =
                right.size();

            double bestScore =
                std::numeric_limits<
                    double
                >::max();

            double bestWidth = 0.0;
            double bestHeading = 0.0;

            for (std::size_t j = rightStart;
                 j < right.size();
                 ++j) {

                const auto& r = right[j];

                const double dx =
                    l.x - r.x;

                const double dy =
                    l.y - r.y;

                const double width =
                    std::hypot(dx, dy);

                if (width < kMinWidth ||
                    width > kMaxWidth) {

                    continue;
                }

                // Both tangents should follow
                // approximately the same direction.

                const double tangentDifference =
                    std::abs(
                        normalizeAngle(
                            l.heading -
                            r.heading
                        )
                    );

                if (tangentDifference >
                    maxTangentDifference) {

                    continue;
                }

                const double heading =
                    std::atan2(

                        std::sin(l.heading) +
                        std::sin(r.heading),

                        std::cos(l.heading) +
                        std::cos(r.heading)
                    );

                const double nx =
                    -std::sin(heading);

                const double ny =
                    std::cos(heading);

                // Left boundary must remain on
                // the positive normal side.

                const double normalAlignment =

                    (dx * nx + dy * ny) /
                    width;

                const double normalError =
                    std::acos(

                        std::clamp(
                            normalAlignment,
                            -1.0,
                            1.0
                        )
                    );

                if (normalError >
                    maxNormalError) {

                    continue;
                }

                double widthPenalty = 0.0;

                if (previousWidth > 0.0) {

                    widthPenalty =
                        std::abs(

                            width -
                            previousWidth

                        ) / previousWidth;

                    if (widthPenalty >
                        kWidthTolerance) {

                        continue;
                    }
                }

                const double cx =
                    0.5 * (l.x + r.x);

                const double cy =
                    0.5 * (l.y + r.y);

                // Start close to the ego vehicle.

                if (output.sections.empty() &&
                    std::hypot(cx, cy) > 4.0) {

                    continue;
                }

                if (!output.sections.empty()) {

                    const auto& previous =
                        output.sections.back();

                    const double forward =

                        (cx - previous.centerX) *
                            std::cos(previous.heading) +

                        (cy - previous.centerY) *
                            std::sin(previous.heading);

                    if (forward <= 0.0) {

                        continue;
                    }
                }

                const double score =

                    3.0 * normalError +

                    2.0 * tangentDifference +

                    4.0 * widthPenalty -

                    0.25 *
                        std::min(
                            l.confidence,
                            r.confidence
                        );

                if (score < bestScore) {

                    bestScore = score;
                    bestIndex = j;
                    bestWidth = width;
                    bestHeading = heading;
                }
            }

            if (bestIndex == right.size()) {

                continue;
            }

            const auto& r =
                right[bestIndex];

            SplineCorridorSection section;

            section.leftX = l.x;
            section.leftY = l.y;

            section.rightX = r.x;
            section.rightY = r.y;

            section.centerX =
                0.5 * (l.x + r.x);

            section.centerY =
                0.5 * (l.y + r.y);

            section.heading =
                bestHeading;

            section.width =
                bestWidth;

            section.confidence =
                std::min(
                    l.confidence,
                    r.confidence
                );

            if (!output.sections.empty()) {

                const auto& previous =
                    output.sections.back();

                const double distance =
                    std::hypot(

                        section.centerX -
                        previous.centerX,

                        section.centerY -
                        previous.centerY
                    );

                if (distance <
                    kSectionSpacing - 0.25) {

                    continue;
                }

                // Do not bridge unsupported gaps.

                if (distance > 3.0) {

                    output.stopReason =
                        "PAIRING_GAP";

                    break;
                }

                const double turn =
                    std::abs(
                        normalizeAngle(

                            section.heading -
                            previous.heading
                        )
                    );

                if (turn >
                    45.0 * kPi / 180.0) {

                    output.stopReason =
                        "PAIRING_HEADING_CHANGE";

                    break;
                }

                section.s =
                    previous.s + distance;
            }

            if (section.s > kMaxCoverage) {

                output.stopReason =
                    "DISTANCE_LIMIT";

                break;
            }

            output.sections.push_back(section);

            previousWidth = section.width;

            // Never pair against an earlier
            // point on the opposite boundary.

            rightStart = bestIndex + 1;
        }
    }

    // ======================================
    // Corridor mesh generation
    // ======================================

    static double signedArea(
        const GroundSurfaceVertex& a,
        const GroundSurfaceVertex& b,
        const GroundSurfaceVertex& c)
    {
        return

            (b.x - a.x) * (c.y - a.y) -

            (b.y - a.y) * (c.x - a.x);
    }

    void buildMesh(
        const GroundStatistics& ground,
        SplineCorridorResult& output) const
    {
        auto& mesh = output.mesh;

        mesh.vertices.clear();
        mesh.indices.clear();

        mesh.statistics =
            GroundSurfaceStatistics{};

        for (const auto& section :
             output.sections) {

            const double dx =
                section.leftX -
                section.rightX;

            const double dy =
                section.leftY -
                section.rightY;

            const double length =
                std::hypot(dx, dy);

            if (length <=
                2.0 * kSafetyMargin) {

                break;
            }

            const double nx = dx / length;
            const double ny = dy / length;

            GroundSurfaceVertex l;
            GroundSurfaceVertex r;

            l.x = static_cast<float>(

                section.leftX -
                kSafetyMargin * nx
            );

            l.y = static_cast<float>(

                section.leftY -
                kSafetyMargin * ny
            );

            r.x = static_cast<float>(

                section.rightX +
                kSafetyMargin * nx
            );

            r.y = static_cast<float>(

                section.rightY +
                kSafetyMargin * ny
            );

            l.z = static_cast<float>(
                planeHeight(
                    l.x, l.y, ground
                )
            );

            r.z = static_cast<float>(
                planeHeight(
                    r.x, r.y, ground
                )
            );

            l.confidence =
                section.confidence;

            r.confidence =
                section.confidence;

            if (!std::isfinite(l.z) ||
                !std::isfinite(r.z)) {

                output.stopReason =
                    "INVALID_MESH_VERTEX";

                break;
            }

            const auto base =
                static_cast<std::uint32_t>(
                    mesh.vertices.size()
                );

            if (base >= 2) {

                const auto& a =
                    mesh.vertices[base - 2];

                const auto& b =
                    mesh.vertices[base - 1];

                // Reject folded or inverted
                // triangles before insertion.

                if (signedArea(a, b, l) <= 1e-6 ||

                    signedArea(b, r, l) <= 1e-6) {

                    output.stopReason =
                        "FOLDED_MESH";

                    break;
                }
            }

            mesh.vertices.push_back(l);
            mesh.vertices.push_back(r);

            if (base >= 2) {

                mesh.indices.insert(

                    mesh.indices.end(),

                    {

                        base - 2,
                        base - 1,
                        base,

                        base - 1,
                        base + 1,
                        base
                    }
                );
            }
        }

        // Retain only mesh-supported sections.

        output.sections.resize(
            mesh.vertices.size() / 2
        );

        if (output.sections.size() < 2 ||
            mesh.indices.empty()) {

            mesh.vertices.clear();
            mesh.indices.clear();

            output.sections.clear();

            output.valid = false;

            return;
        }

        output.forwardCoverage =
            output.sections.back().s;

        output.minWidth =
            std::numeric_limits<double>::max();

        output.maxWidth = 0.0;

        for (const auto& section :
             output.sections) {

            output.minWidth =
                std::min(
                    output.minWidth,
                    section.width
                );

            output.maxWidth =
                std::max(
                    output.maxWidth,
                    section.width
                );
        }

        mesh.statistics.vertices =
            mesh.vertices.size();

        mesh.statistics.triangles =
            mesh.indices.size() / 3;

        output.valid =
            output.forwardCoverage > 0.0;

        mesh.statistics.valid =
            output.valid;
    }
};
