#include <chrono>
#pragma once

#include "TemporalCorridorStabilizer.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

struct CorridorMapObservation
{
    GroundSurfaceVertex left{};
    GroundSurfaceVertex right{};

    double timestamp = 0.0;

    double heading = 0.0;
    double width = 0.0;

    float confidence = 0.0f;

    std::uint32_t observations = 1;
};

struct CorridorMapStatistics
{
    std::size_t inputSections = 0;
    std::size_t acceptedSections = 0;

    std::size_t inserted = 0;
    std::size_t updated = 0;

    std::size_t rejected = 0;
    std::size_t expired = 0;
    std::size_t pruned = 0;

    std::size_t storedSections = 0;

    double oldestAge = 0.0;
    double processingTimeMs = 0.0;

    bool valid = false;

    const char* mode = "EMPTY";
};

class PersistentCorridorMap
{
public:

    static constexpr double kMaxAge = 0.35;

    static constexpr double kMapRadius = 80.0;

    static constexpr double kAssociationGate = 0.60;

    static constexpr double kMaxWidthError = 0.15;

    static constexpr double kMaxHeadingError =
        25.0 * 3.14159265358979323846 / 180.0;

    static constexpr std::size_t kMaxSections = 512;

    void reset()
    {
        observations_.clear();

        lastTimestamp_ = -1.0;

        stats_ = CorridorMapStatistics{};
    }

    const CorridorMapStatistics&
    statistics() const
    {
        return stats_;
    }

    const std::vector<CorridorMapObservation>&
    observations() const
    {
        return observations_;
    }


    // F1_MAP_CONTRADICTION_REMOVAL

    std::size_t removeRejected(

        const std::vector<std::size_t>& indices)
    {
        if (indices.empty()) {

            return 0;
        }

        std::vector<bool> rejected(

            observations_.size(),

            false
        );

        for (const auto index : indices) {

            if (index < rejected.size()) {

                rejected[index] = true;
            }
        }

        std::vector<CorridorMapObservation> retained;

        retained.reserve(observations_.size());

        std::size_t removed = 0;

        for (std::size_t i = 0;

             i < observations_.size();

             ++i) {

            if (rejected[i]) {

                ++removed;

            } else {

                retained.push_back(
                    observations_[i]
                );
            }
        }

        observations_.swap(retained);

        stats_.storedSections =
            observations_.size();

        stats_.valid =
            !observations_.empty();

        stats_.oldestAge = 0.0;

        for (const auto& o : observations_) {

            stats_.oldestAge =
                std::max(

                    stats_.oldestAge,

                    lastTimestamp_ -
                        o.timestamp
                );
        }

        return removed;
    }

    bool update(

        const GroundSurfaceMesh& fresh,

        const BoundaryTrackingPose& pose)
    {
        using Clock =
            std::chrono::steady_clock;

        const auto start = Clock::now();

        stats_ = CorridorMapStatistics{};

        const auto finish = [&]() {

            stats_.storedSections =
                observations_.size();

            stats_.valid =
                !observations_.empty();

            stats_.processingTimeMs =
                std::chrono::duration<
                    double, std::milli
                >(
                    Clock::now() - start
                ).count();

            return stats_.valid;
        };

        // ==================================
        // 1. Validate acquisition pose
        // ==================================

        if (!validPose(pose)) {

            reset();

            stats_.mode = "INVALID_POSE";

            return finish();
        }

        if (pose.timestamp < lastTimestamp_) {

            reset();
        }

        if (pose.timestamp == lastTimestamp_) {

            stats_.mode = "DUPLICATE_SCAN";

            return finish();
        }

        lastTimestamp_ = pose.timestamp;

        // ==================================
        // 2. Expire stale observations
        // ==================================

        prune(pose);

        // ==================================
        // 3. Validate fresh mesh
        // ==================================

        if (!fresh.statistics.valid ||

            fresh.vertices.size() < 4 ||

            fresh.vertices.size() % 2 != 0 ||

            fresh.indices.size() % 3 != 0) {

            stats_.mode = "NO_FRESH_GEOMETRY";

            return finish();
        }

        const std::size_t sectionCount =
            fresh.vertices.size() / 2;

        stats_.inputSections =
            sectionCount;

        // Only store sections belonging
        // to connected, valid triangles.

        std::vector<bool> supported(
            sectionCount,
            false
        );

        for (std::size_t i = 0;

             i + 3 < fresh.vertices.size();

             i += 2) {

            if (connectedSegment(fresh, i)) {

                supported[i / 2] = true;

                supported[i / 2 + 1] = true;
            }
        }

        // ==================================
        // 4. Insert fresh world observations
        // ==================================

        for (std::size_t i = 0;

             i < sectionCount;

             ++i) {

            if (!supported[i]) {

                ++stats_.rejected;

                continue;
            }

            const auto& left =
                fresh.vertices[2 * i];

            const auto& right =
                fresh.vertices[2 * i + 1];

            if (!finiteVertex(left) ||
                !finiteVertex(right)) {

                ++stats_.rejected;

                continue;
            }

            CorridorMapObservation sample;

            sample.left = toWorld(left, pose);

            sample.right = toWorld(right, pose);

            sample.timestamp = pose.timestamp;

            sample.confidence =
                std::clamp(

                    std::min(
                        left.confidence,
                        right.confidence
                    ),

                    0.0f,

                    1.0f
                );

            const double nx =
                sample.left.x -
                sample.right.x;

            const double ny =
                sample.left.y -
                sample.right.y;

            sample.width =
                std::hypot(nx, ny);

            sample.heading =
                std::atan2(-nx, ny);

            if (sample.width < 3.0 ||

                sample.width > 40.0 ||

                sample.confidence < 0.15f) {

                ++stats_.rejected;

                continue;
            }

            insertOrUpdate(sample);

            ++stats_.acceptedSections;
        }

        // ==================================
        // 5. Enforce bounded map capacity
        // ==================================

        while (observations_.size() >
               kMaxSections) {

            auto oldest = std::min_element(

                observations_.begin(),

                observations_.end(),

                [](const auto& a,
                   const auto& b) {

                    return a.timestamp <
                           b.timestamp;
                }
            );

            observations_.erase(oldest);

            ++stats_.pruned;
        }

        for (const auto& observation :
             observations_) {

            stats_.oldestAge =
                std::max(

                    stats_.oldestAge,

                    pose.timestamp -
                    observation.timestamp
                );
        }

        stats_.mode =

            stats_.acceptedSections > 0

                ? "MAP_UPDATED"

                : "MAP_RETAINED";

        return finish();
    }

private:

    std::vector<CorridorMapObservation>
        observations_;

    double lastTimestamp_ = -1.0;

    CorridorMapStatistics stats_;

    static bool finiteVertex(
        const GroundSurfaceVertex& vertex)
    {
        return

            std::isfinite(vertex.x) &&

            std::isfinite(vertex.y) &&

            std::isfinite(vertex.z) &&

            std::isfinite(vertex.confidence);
    }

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

    static double centreX(
        const CorridorMapObservation& o)
    {
        return 0.5 * (o.left.x + o.right.x);
    }

    static double centreY(
        const CorridorMapObservation& o)
    {
        return 0.5 * (o.left.y + o.right.y);
    }

    // ======================================
    // Remove stale or distant observations
    // ======================================

    void prune(
        const BoundaryTrackingPose& pose)
    {
        observations_.erase(

            std::remove_if(

                observations_.begin(),

                observations_.end(),

                [&](const auto& o) {

                    const double age =
                        pose.timestamp -
                        o.timestamp;

                    if (age < 0.0 ||
                        age > kMaxAge) {

                        ++stats_.expired;

                        return true;
                    }

                    const double distance =
                        std::hypot(

                            centreX(o) -
                            pose.position[0],

                            centreY(o) -
                            pose.position[1]
                        );

                    if (distance > kMapRadius) {

                        ++stats_.pruned;

                        return true;
                    }

                    return false;
                }
            ),

            observations_.end()
        );
    }

    // ======================================
    // Associate fresh observations in world
    // coordinates
    // ======================================

    void insertOrUpdate(
        const CorridorMapObservation& sample)
    {
        std::size_t best =
            observations_.size();

        double bestScore =
            std::numeric_limits<double>::max();

        for (std::size_t i = 0;

             i < observations_.size();

             ++i) {

            const auto& existing =
                observations_[i];

            // Prevent multiple observations
            // from one scan refreshing a node.

            if (existing.timestamp ==
                sample.timestamp) {

                continue;
            }

            const double centreError =
                std::hypot(

                    centreX(sample) -
                    centreX(existing),

                    centreY(sample) -
                    centreY(existing)
                );

            if (centreError >
                kAssociationGate) {

                continue;
            }

            const double leftError =
                std::hypot(

                    sample.left.x -
                    existing.left.x,

                    sample.left.y -
                    existing.left.y
                );

            const double rightError =
                std::hypot(

                    sample.right.x -
                    existing.right.x,

                    sample.right.y -
                    existing.right.y
                );

            if (leftError > kAssociationGate ||

                rightError > kAssociationGate) {

                continue;
            }

            const double widthError =

                std::abs(

                    sample.width -
                    existing.width

                ) / existing.width;

            if (widthError >
                kMaxWidthError) {

                continue;
            }

            const double headingError =
                std::abs(

                    std::remainder(

                        sample.heading -
                        existing.heading,

                        2.0 *
                        3.14159265358979323846
                    )
                );

            if (headingError >
                kMaxHeadingError) {

                continue;
            }

            const double score =

                centreError +

                0.5 * (

                    leftError +

                    rightError
                ) +

                widthError +

                headingError;

            if (score < bestScore) {

                bestScore = score;

                best = i;
            }
        }

        if (best == observations_.size()) {

            observations_.push_back(sample);

            ++stats_.inserted;

            return;
        }

        auto& existing =
            observations_[best];

        const std::uint32_t count =

            existing.observations <
                1000000

                ? existing.observations + 1

                : existing.observations;

        // Store latest fresh geometry rather
        // than recursively averaging old data.

        existing = sample;

        existing.observations = count;

        ++stats_.updated;
    }

    // ======================================
    // Verify connected paired mesh topology
    // ======================================

    static bool connectedSegment(

        const GroundSurfaceMesh& mesh,

        std::size_t base)
    {
        bool first = false;

        bool second = false;

        for (std::size_t k = 0;

             k + 2 < mesh.indices.size();

             k += 3) {

            const auto a = mesh.indices[k];

            const auto b = mesh.indices[k + 1];

            const auto c = mesh.indices[k + 2];

            if (a == base &&

                b == base + 1 &&

                c == base + 2) {

                first = true;
            }

            if (a == base + 1 &&

                b == base + 3 &&

                c == base + 2) {

                second = true;
            }

            if (first && second) {

                const auto& l0 =
                    mesh.vertices[base];

                const auto& r0 =
                    mesh.vertices[base + 1];

                const auto& l1 =
                    mesh.vertices[base + 2];

                const auto& r1 =
                    mesh.vertices[base + 3];

                if (!finiteVertex(l0) ||
                    !finiteVertex(r0) ||
                    !finiteVertex(l1) ||
                    !finiteVertex(r1)) {

                    return false;
                }

                return

                    signedArea(l0, r0, l1) > 1e-6 &&

                    signedArea(r0, r1, l1) > 1e-6;
            }
        }

        return false;
    }

    static double signedArea(

        const GroundSurfaceVertex& a,

        const GroundSurfaceVertex& b,

        const GroundSurfaceVertex& c)
    {
        return

            (b.x - a.x) * (c.y - a.y) -

            (b.y - a.y) * (c.x - a.x);
    }
};
