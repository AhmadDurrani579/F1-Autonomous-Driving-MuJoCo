#pragma once

#include "TemporalCorridorStabilizer.h"
#include "ContinuousCorridorAssociation.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>
#include <utility>

struct CorridorPersistenceStatistics
{
    double age = 0.0;

    std::size_t heldSections = 0;
    std::size_t heldTriangles = 0;

    std::size_t contradictionPoints = 0;

    bool historicalOnly = false;
    bool extended = false;
    bool expired = false;

    const char* mode = "CURRENT";
};

class CorridorPersistence
{
public:

    using PointCloud =
        PointCloudConverter::PointCloud;

    static constexpr double kMaxAge = 0.15;

    static constexpr double kAssociationGate = 0.9;

    static constexpr double kMaxJoinDistance = 3.0;

    static constexpr std::size_t kMaxVertices = 70;

    void reset()
    {
        history_ = GroundSurfaceMesh{};

        historyTimestamp_ = -1.0;
        lastTimestamp_ = -1.0;

        stats_ =
            CorridorPersistenceStatistics{};
    }

    const CorridorPersistenceStatistics&
    statistics() const
    {
        return stats_;
    }

    bool update(

        const GroundSurfaceMesh& current,

        const BoundaryTrackingPose& pose,

        const PointCloud& nonGround,

        const GroundStatistics& ground,

        GroundSurfaceMesh& output)
    {
        stats_ =
            CorridorPersistenceStatistics{};

        output = current;

        // ==================================
        // 1. Validate pose and ground
        // ==================================

        if (!validPose(pose) ||
            !ground.groundDetected ||
            !std::isfinite(ground.planeA) ||
            !std::isfinite(ground.planeB) ||
            !std::isfinite(ground.planeC) ||
            !std::isfinite(ground.planeD) ||
            std::abs(ground.planeC) < 1e-6) {

            reset();

            stats_.mode = "INVALID_CONTEXT";

            return output.statistics.valid;
        }

        if (pose.timestamp < lastTimestamp_) {

            reset();
        }

        lastTimestamp_ = pose.timestamp;

        const bool currentValid =
            validStrip(current);

        const double age =
            pose.timestamp -
            historyTimestamp_;

        const bool historyReady =

            historyTimestamp_ >= 0.0 &&

            age > 0.0 &&

            age <= kMaxAge &&

            validStrip(history_);

        stats_.age =
            historyReady ? age : 0.0;

        // ==================================
        // 2. Expire old geometry
        // ==================================

        if (!historyReady) {

            if (historyTimestamp_ >= 0.0 &&
                age > kMaxAge) {

                clearHistory();

                stats_.expired = true;
            }

            if (currentValid) {

                remember(current, pose);

                stats_.mode = "CURRENT";

            } else {

                stats_.mode = "NO_HISTORY";
            }

            return output.statistics.valid;
        }

        // ==================================
        // 3. World -> current LiDAR frame
        // ==================================

        GroundSurfaceMesh historical =
            history_;

        for (auto& vertex :
             historical.vertices) {

            vertex = transform(
                vertex,
                pose,
                false
            );
        }

        if (!validStrip(historical)) {

            clearHistory();

            if (currentValid) {

                remember(current, pose);
            }

            stats_.mode = "INVALID_HISTORY";

            return output.statistics.valid;
        }

        // ==================================
        // 4. Handle temporary total loss
        // ==================================

        if (!current.statistics.valid) {

            GroundSurfaceMesh held;

            for (
                std::size_t i = 0;

                i + 1 <
                    historical.vertices.size();

                i += 2
            ) {

                auto l =
                    historical.vertices[i];

                auto r =
                    historical.vertices[i + 1];

                const double cx =
                    0.5 * (l.x + r.x);

                const double cy =
                    0.5 * (l.y + r.y);

                // Remove geometry already
                // passed by the vehicle.

                if (held.vertices.empty() &&
                    cx < -2.0) {

                    continue;
                }

                // Reject detached corridors.

                if (held.vertices.empty() &&
                    std::hypot(cx, cy) > 5.0) {

                    break;
                }

                decay(l, age);
                decay(r, age);

                held.vertices.push_back(l);
                held.vertices.push_back(r);
            }

            rebuildIndices(held);

            if (!validStrip(held)) {

                clearHistory();

                stats_.mode =
                    "HOLD_GEOMETRY_REJECTED";

                return false;
            }

            const auto contradictions =
                countContradictions(
                    held,
                    0,
                    nonGround,
                    ground
                );

            stats_.contradictionPoints =
                contradictions;

            if (contradictions > 0) {

                clearHistory();

                stats_.mode =
                    "HOLD_CONTRADICTION";

                return false;
            }

            output = std::move(held);

            stats_.historicalOnly = true;

            stats_.heldSections =
                output.vertices.size() / 2;

            stats_.heldTriangles =
                output.indices.size() / 3;

            stats_.mode =
                "HISTORICAL_ONLY";

            // Never refresh the historical
            // timestamp from held geometry.

            return true;
        }

        // Do not extend meshes whose topology
        // is not a continuous paired strip.

        if (!currentValid) {

            clearHistory();

            stats_.mode =
                "CURRENT_TOPOLOGY_UNSUPPORTED";

            return output.statistics.valid;
        }

        // ==================================
        // 5. Match the current corridor end
        // ==================================

        const auto& currentLeft =
            current.vertices[
                current.vertices.size() - 2
            ];

        const auto& currentRight =
            current.vertices.back();

        // F1_CONTINUOUS_PERSISTENCE

        ContinuousCorridorAssociation association;

        ContinuousCorridorMatch continuousMatch;

        const bool associated =
            association.match(

                historical,

                currentLeft,

                currentRight,

                0,

                0.0,

                kAssociationGate,

                continuousMatch
            );

        if (!associated) {

            remember(current, pose);

            stats_.mode =
                "CURRENT_NO_EXTENSION";

            return true;
        }

        // First historical section after
        // the interpolated cross-section.

        std::size_t firstTailVertex =

            2 * (
                continuousMatch.segmentIndex + 1
            );

        // If the match lies very close to
        // the segment endpoint, advance
        // to the next historical section.

        const auto& tailLeft =
            historical.vertices[firstTailVertex];

        const auto& tailRight =
            historical.vertices[firstTailVertex + 1];

        const double firstDistance =
            std::hypot(

                0.5 * (

                    tailLeft.x +
                    tailRight.x -

                    currentLeft.x -
                    currentRight.x
                ),

                0.5 * (

                    tailLeft.y +
                    tailRight.y -

                    currentLeft.y -
                    currentRight.y
                )
            );

        if (firstDistance < 0.3) {

            firstTailVertex += 2;
        }

        if (firstTailVertex + 1 >=
            historical.vertices.size()) {

            remember(current, pose);

            stats_.mode =
                "CURRENT_NO_EXTENSION";

            return true;
        }

        // ==================================
        // 6. Append supported historical tail
        // ==================================

        GroundSurfaceMesh candidate =
            current;

        const std::size_t originalVertices =
            current.vertices.size();

        for (
            std::size_t i = firstTailVertex;

            i + 1 <
                historical.vertices.size();

            i += 2
        ) {

            if (candidate.vertices.size() + 2 >
                kMaxVertices) {

                break;
            }

            auto l =
                historical.vertices[i];

            auto r =
                historical.vertices[i + 1];

            const auto& previousLeft =
                candidate.vertices[
                    candidate.vertices.size() - 2
                ];

            const auto& previousRight =
                candidate.vertices.back();

            const double dx =

                0.5 *
                (
                    l.x + r.x -

                    previousLeft.x -

                    previousRight.x
                );

            const double dy =

                0.5 *
                (
                    l.y + r.y -

                    previousLeft.y -

                    previousRight.y
                );

            const double distance =
                std::hypot(dx, dy);


            // The right-to-left boundary normal
            // determines the local forward direction.

            const double normalX =

                previousLeft.x -
                previousRight.x;

            const double normalY =

                previousLeft.y -
                previousRight.y;

            const double forwardAlignment =

                dx * normalY -

                dy * normalX;

            if (forwardAlignment <= 0.0) {

                break;
            }

            if (distance < 0.3 ||
                distance > kMaxJoinDistance) {

                break;
            }

            const double width =
                std::hypot(

                    l.x - r.x,

                    l.y - r.y
                );

            const double previousWidth =
                std::hypot(

                    previousLeft.x -
                    previousRight.x,

                    previousLeft.y -
                    previousRight.y
                );

            if (previousWidth < 1e-6 ||

                std::abs(
                    width - previousWidth
                ) / previousWidth > 0.15) {

                break;
            }

            decay(l, age);
            decay(r, age);

            candidate.vertices.push_back(l);
            candidate.vertices.push_back(r);
        }

        if (candidate.vertices.size() ==
            originalVertices) {

            remember(current, pose);

            stats_.mode =
                "CURRENT_NO_EXTENSION";

            return true;
        }

        rebuildIndices(candidate);

        if (!validStrip(candidate)) {

            remember(current, pose);

            stats_.mode =
                "EXTENSION_GEOMETRY_REJECTED";

            return true;
        }

        // ==================================
        // 7. Check newly appended triangles
        // ==================================

        const std::size_t firstTriangle =
            current.indices.size() / 3;

        stats_.contradictionPoints =
            countContradictions(

                candidate,

                firstTriangle,

                nonGround,

                ground
            );

        if (stats_.contradictionPoints > 0) {

            clearHistory();

            remember(current, pose);

            stats_.mode =
                "EXTENSION_CONTRADICTION";

            return true;
        }

        output = std::move(candidate);

        stats_.extended = true;

        stats_.heldSections =

            (
                output.vertices.size() -
                originalVertices
            ) / 2;

        stats_.heldTriangles =

            output.indices.size() / 3 -

            firstTriangle;

        stats_.mode =
            "CURRENT_WITH_HISTORY";

        // Preserve the original history
        // timestamp until the extension
        // expires. Do not store this output.

        return true;
    }

private:

    GroundSurfaceMesh history_;

    double historyTimestamp_ = -1.0;

    double lastTimestamp_ = -1.0;

    CorridorPersistenceStatistics stats_;

    void clearHistory()
    {
        history_ = GroundSurfaceMesh{};

        historyTimestamp_ = -1.0;
    }

    static bool validPose(
        const BoundaryTrackingPose& pose)
    {
        if (!pose.valid ||
            !std::isfinite(pose.timestamp)) {

            return false;
        }

        for (double v : pose.position) {

            if (!std::isfinite(v)) {

                return false;
            }
        }

        for (double v : pose.rotation) {

            if (!std::isfinite(v)) {

                return false;
            }
        }

        return true;
    }

    void remember(

        const GroundSurfaceMesh& mesh,

        const BoundaryTrackingPose& pose)
    {
        if (!validStrip(mesh)) {

            return;
        }

        // Duplicate timestamps must not
        // refresh historical observations.

        if (pose.timestamp <=
            historyTimestamp_) {

            return;
        }

        history_ = mesh;

        for (auto& vertex :
             history_.vertices) {

            vertex = transform(
                vertex,
                pose,
                true
            );
        }

        historyTimestamp_ =
            pose.timestamp;
    }

    static GroundSurfaceVertex transform(

        const GroundSurfaceVertex& vertex,

        const BoundaryTrackingPose& pose,

        bool world)
    {
        GroundSurfaceVertex result =
            vertex;

        const auto& r =
            pose.rotation;

        if (world) {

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

        } else {

            const double dx =
                vertex.x - pose.position[0];

            const double dy =
                vertex.y - pose.position[1];

            const double dz =
                vertex.z - pose.position[2];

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
        }

        return result;
    }

    static void decay(

        GroundSurfaceVertex& vertex,

        double age)
    {
        const double factor =
            std::clamp(

                1.0 - age / kMaxAge,

                0.0,

                1.0
            );

        vertex.confidence =
            static_cast<float>(

                std::clamp(

                    static_cast<double>(
                        vertex.confidence
                    ),

                    0.0,

                    0.5

                ) * factor
            );
    }

    static void rebuildIndices(
        GroundSurfaceMesh& mesh)
    {
        mesh.indices.clear();

        for (
            std::uint32_t i = 0;

            i + 3 < mesh.vertices.size();

            i += 2
        ) {

            mesh.indices.insert(

                mesh.indices.end(),

                {

                    i,
                    i + 1,
                    i + 2,

                    i + 1,
                    i + 3,
                    i + 2
                }
            );
        }

        mesh.statistics =
            GroundSurfaceStatistics{};

        mesh.statistics.vertices =
            mesh.vertices.size();

        mesh.statistics.triangles =
            mesh.indices.size() / 3;

        mesh.statistics.valid =
            !mesh.indices.empty();
    }

    static double area(

        const GroundSurfaceVertex& a,

        const GroundSurfaceVertex& b,

        double x,

        double y)
    {
        return

            (b.x - a.x) * (y - a.y) -

            (b.y - a.y) * (x - a.x);
    }

    static bool validStrip(
        const GroundSurfaceMesh& mesh)
    {
        const auto n =
            mesh.vertices.size();

        if (!mesh.statistics.valid ||

            n < 4 ||

            n > kMaxVertices ||

            n % 2 != 0 ||

            mesh.indices.size() !=
                (n / 2 - 1) * 6) {

            return false;
        }

        for (const auto& v :
             mesh.vertices) {

            if (!std::isfinite(v.x) ||

                !std::isfinite(v.y) ||

                !std::isfinite(v.z) ||

                !std::isfinite(v.confidence)) {

                return false;
            }
        }

        for (
            std::uint32_t i = 0;

            i + 3 < n;

            i += 2
        ) {

            const std::size_t k =
                (i / 2) * 6;

            const std::uint32_t expected[] = {

                i,
                i + 1,
                i + 2,

                i + 1,
                i + 3,
                i + 2
            };

            for (int j = 0;
                 j < 6;
                 ++j) {

                if (mesh.indices[k + j] !=
                    expected[j]) {

                    return false;
                }
            }

            const auto& a =
                mesh.vertices[i];

            const auto& b =
                mesh.vertices[i + 1];

            const auto& c =
                mesh.vertices[i + 2];

            const auto& d =
                mesh.vertices[i + 3];

            if (area(a, b, c.x, c.y) <= 1e-6 ||

                area(b, d, c.x, c.y) <= 1e-6) {

                return false;
            }
        }

        return true;
    }

    static std::size_t countContradictions(

        const GroundSurfaceMesh& mesh,

        std::size_t firstTriangle,

        const PointCloud& cloud,

        const GroundStatistics& ground)
    {
        std::size_t count = 0;

        for (const auto& p : cloud) {

            if (!std::isfinite(p.x) ||
                !std::isfinite(p.y) ||
                !std::isfinite(p.z)) {

                continue;
            }

            const double groundZ = -(

                ground.planeA * p.x +

                ground.planeB * p.y +

                ground.planeD

            ) / ground.planeC;

            const double height =
                p.z - groundZ;

            if (height < 0.20 ||
                height > 3.0) {

                continue;
            }

            for (
                std::size_t i =
                    firstTriangle * 3;

                i + 2 <
                    mesh.indices.size();

                i += 3
            ) {

                const auto& a =
                    mesh.vertices[
                        mesh.indices[i]
                    ];

                const auto& b =
                    mesh.vertices[
                        mesh.indices[i + 1]
                    ];

                const auto& c =
                    mesh.vertices[
                        mesh.indices[i + 2]
                    ];

                const bool inside =

                    area(a, b, p.x, p.y)
                        >= -1e-6 &&

                    area(b, c, p.x, p.y)
                        >= -1e-6 &&

                    area(c, a, p.x, p.y)
                        >= -1e-6;

                if (inside) {

                    ++count;

                    break;
                }
            }
        }

        return count;
    }
};
