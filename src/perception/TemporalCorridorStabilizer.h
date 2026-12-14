#pragma once

#include "TemporalBoundaryTracker.h"
#include "ContinuousCorridorAssociation.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

struct CorridorStabilizationStatistics
{
    std::size_t currentVertices = 0;
    std::size_t outputVertices = 0;

    std::size_t matchedSections = 0;
    std::size_t smoothedSections = 0;

    std::size_t heldTriangles = 0;

    double historyAge = 0.0;
    double processingTimeMs = 0.0;

    bool historicalOnly = false;
    bool contradictionDetected = false;
    bool valid = false;

    const char* mode = "EMPTY";
};

class TemporalCorridorStabilizer
{
public:

    static constexpr double kHistoryAge = 0.15;

    static constexpr double kAssociationGate = 0.60;

    static constexpr double kCurrentWeight = 0.75;

    static constexpr double kPreviousWeight = 0.25;

    static constexpr std::size_t kMaxVertices = 70;

    void reset()
    {
        previousWorld_ = GroundSurfaceMesh{};

        previousTimestamp_ = -1.0;

        statistics_ =
            CorridorStabilizationStatistics{};
    }

    const CorridorStabilizationStatistics&
    statistics() const
    {
        return statistics_;
    }

    bool update(
        const GroundSurfaceMesh& current,
        const BoundaryTrackingPose& pose,
        GroundSurfaceMesh& output)
    {
        using Clock =
            std::chrono::steady_clock;

        const auto start = Clock::now();

        output = GroundSurfaceMesh{};

        statistics_ =
            CorridorStabilizationStatistics{};

        statistics_.currentVertices =
            current.vertices.size();

        const auto finish = [&]() {

            statistics_.outputVertices =
                output.vertices.size();

            statistics_.valid =
                output.statistics.valid;

            statistics_.processingTimeMs =
                std::chrono::duration<
                    double, std::milli
                >(
                    Clock::now() - start
                ).count();

            return statistics_.valid;
        };

        // ==================================
        // 1. Validate acquisition pose
        // ==================================

        if (!validPose(pose)) {

            reset();

            statistics_.mode =
                "INVALID_POSE";

            return finish();
        }

        if (previousTimestamp_ >= 0.0 &&
            pose.timestamp < previousTimestamp_) {

            reset();
        }

        const double age =
            pose.timestamp -
            previousTimestamp_;

        const bool historyReady =

            previousTimestamp_ >= 0.0 &&

            age > 0.0 &&

            age <= kHistoryAge &&

            validMesh(previousWorld_);

        statistics_.historyAge =
            historyReady ? age : 0.0;

        GroundSurfaceMesh previousLocal;

        if (historyReady) {

            previousLocal = previousWorld_;

            for (auto& vertex :
                 previousLocal.vertices) {

                vertex = toLocal(
                    vertex,
                    pose
                );
            }
        }

        // ==================================
        // 2. Missing current corridor
        // ==================================

        if (!validMesh(current)) {

            // Do not interpret missing geometry
            // as permission to invent road.

            // Historical persistence will be
            // activated separately after current
            // obstacle evidence is connected.

            statistics_.mode =
                "CURRENT_INVALID";

            return finish();
        }

        // Current measurements take priority.

        output = current;

        statistics_.mode =
            "CURRENT";

        // ==================================
        // 3. Associate complete cross-sections
        // ==================================

        if (historyReady &&
            validMesh(previousLocal)) {

            // F1_CONTINUOUS_SMOOTHING

            ContinuousCorridorAssociation association;

            std::size_t historyStart = 0;

            double minimumProgress = 0.0;

            for (
                std::size_t i = 0;

                i + 1 < output.vertices.size();

                i += 2
            ) {

                const auto& left =
                    current.vertices[i];

                const auto& right =
                    current.vertices[i + 1];

                ContinuousCorridorMatch match;

                const bool associated =
                    association.match(

                        previousLocal,

                        left,

                        right,

                        historyStart,

                        minimumProgress,

                        kAssociationGate,

                        match
                    );

                if (!associated) {

                    continue;
                }

                ++statistics_.matchedSections;

                // Multiple current sections may
                // match the same historical segment.

                historyStart =
                    match.segmentIndex;

                minimumProgress =

                    static_cast<double>(
                        match.segmentIndex
                    ) +

                    match.interpolation;

                blend(

                    output.vertices[i],

                    match.left
                );

                blend(

                    output.vertices[i + 1],

                    match.right
                );

                ++statistics_.smoothedSections;
            }
        }

        // ==================================
        // 4. Validate smoothed geometry
        // ==================================

        if (!validMesh(output)) {

            // If smoothing creates an invalid
            // triangle, retain current geometry.

            output = current;

            statistics_.smoothedSections = 0;

            statistics_.mode =
                "SMOOTHING_REJECTED";

        } else if (
            statistics_.smoothedSections > 0
        ) {

            statistics_.mode =
                "SMOOTHED";
        }

        // ==================================
        // 5. Store current measured geometry
        // ==================================

        // Store current geometry, not output.
        // This prevents recursive smoothing
        // from reinforcing historical errors.

        previousWorld_ = current;

        for (auto& vertex :
             previousWorld_.vertices) {

            vertex = toWorld(
                vertex,
                pose
            );
        }

        previousTimestamp_ =
            pose.timestamp;

        return finish();
    }

private:

    GroundSurfaceMesh previousWorld_;

    double previousTimestamp_ = -1.0;

    CorridorStabilizationStatistics statistics_;

    static bool validPose(
        const BoundaryTrackingPose& pose)
    {
        if (!pose.valid ||
            !std::isfinite(pose.timestamp)) {

            return false;
        }

        for (double value : pose.position) {

            if (!std::isfinite(value)) {

                return false;
            }
        }

        for (double value : pose.rotation) {

            if (!std::isfinite(value)) {

                return false;
            }
        }

        return true;
    }

    static GroundSurfaceVertex toWorld(

        const GroundSurfaceVertex& vertex,

        const BoundaryTrackingPose& pose)
    {
        GroundSurfaceVertex result = vertex;

        const auto& r = pose.rotation;

        result.x = static_cast<float>(

            pose.position[0] +

            r[0] * vertex.x +
            r[1] * vertex.y +
            r[2] * vertex.z
        );

        result.y = static_cast<float>(

            pose.position[1] +

            r[3] * vertex.x +
            r[4] * vertex.y +
            r[5] * vertex.z
        );

        result.z = static_cast<float>(

            pose.position[2] +

            r[6] * vertex.x +
            r[7] * vertex.y +
            r[8] * vertex.z
        );

        return result;
    }

    static GroundSurfaceVertex toLocal(

        const GroundSurfaceVertex& vertex,

        const BoundaryTrackingPose& pose)
    {
        GroundSurfaceVertex result = vertex;

        const double dx =
            vertex.x - pose.position[0];

        const double dy =
            vertex.y - pose.position[1];

        const double dz =
            vertex.z - pose.position[2];

        const auto& r = pose.rotation;

        result.x = static_cast<float>(

            r[0] * dx +
            r[3] * dy +
            r[6] * dz
        );

        result.y = static_cast<float>(

            r[1] * dx +
            r[4] * dy +
            r[7] * dz
        );

        result.z = static_cast<float>(

            r[2] * dx +
            r[5] * dy +
            r[8] * dz
        );

        return result;
    }

    static void blend(

        GroundSurfaceVertex& current,

        const GroundSurfaceVertex& previous)
    {
        current.x = static_cast<float>(

            kCurrentWeight * current.x +

            kPreviousWeight * previous.x
        );

        current.y = static_cast<float>(

            kCurrentWeight * current.y +

            kPreviousWeight * previous.y
        );

        // Preserve current ground height.
        // Do not move geometry vertically
        // using old ground estimates.

        current.confidence = std::min(

            current.confidence,

            static_cast<float>(

                kCurrentWeight *
                    current.confidence +

                kPreviousWeight *
                    previous.confidence
            )
        );
    }

    static bool validMesh(
        const GroundSurfaceMesh& mesh)
    {
        if (!mesh.statistics.valid ||

            mesh.vertices.size() < 4 ||

            mesh.vertices.size() >
                kMaxVertices ||

            mesh.vertices.size() % 2 != 0 ||

            mesh.indices.empty() ||

            mesh.indices.size() % 3 != 0) {

            return false;
        }

        for (const auto& vertex :
             mesh.vertices) {

            if (!std::isfinite(vertex.x) ||
                !std::isfinite(vertex.y) ||
                !std::isfinite(vertex.z) ||
                !std::isfinite(
                    vertex.confidence
                )) {

                return false;
            }
        }

        for (std::size_t i = 0;

             i + 2 < mesh.indices.size();

             i += 3) {

            const auto ia = mesh.indices[i];
            const auto ib = mesh.indices[i + 1];
            const auto ic = mesh.indices[i + 2];

            if (ia >= mesh.vertices.size() ||
                ib >= mesh.vertices.size() ||
                ic >= mesh.vertices.size()) {

                return false;
            }

            const auto& a =
                mesh.vertices[ia];

            const auto& b =
                mesh.vertices[ib];

            const auto& c =
                mesh.vertices[ic];

            const double area =

                (b.x - a.x) * (c.y - a.y) -

                (b.y - a.y) * (c.x - a.x);

            if (area <= 1e-6) {

                return false;
            }
        }

        return true;
    }
};
