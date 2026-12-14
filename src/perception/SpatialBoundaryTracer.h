#pragma once

#include "RoadCorridorEstimator.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <map>
#include <utility>
#include <vector>

struct SpatialBoundaryPoint
{
    double x = 0.0;
    double y = 0.0;

    double s = 0.0;

    float confidence = 0.0f;

    std::size_t support = 0;
};

struct SpatialBoundaryTrace
{
    std::vector<SpatialBoundaryPoint> points;

    double length = 0.0;

    bool valid = false;

    const char* stopReason = "NOT_STARTED";
};

struct SpatialBoundaryResult
{
    SpatialBoundaryTrace left;
    SpatialBoundaryTrace right;

    std::size_t candidatePoints = 0;
    std::size_t occupiedCells = 0;

    bool valid = false;
};

class SpatialBoundaryTracer
{
public:

    using PointCloud =
        PointCloudConverter::PointCloud;

    static constexpr double kCellSize = 0.5;

    static constexpr double kMaxLink = 2.5;

    static constexpr double kMinLink = 0.45;

    static constexpr double kMaxLength = 65.0;

    static constexpr std::size_t kMaxPoints = 128;

    static constexpr double kPi =
        3.14159265358979323846;

    bool trace(
        const PointCloud& cloud,
        const GroundStatistics& ground,
        SpatialBoundaryResult& result)
    {
        result = SpatialBoundaryResult{};

        cells_.clear();
        nodes_.clear();

        if (!ground.groundDetected ||
            !std::isfinite(ground.planeA) ||
            !std::isfinite(ground.planeB) ||
            !std::isfinite(ground.planeC) ||
            !std::isfinite(ground.planeD) ||
            std::abs(ground.planeC) < 1e-6) {

            return false;
        }

        // ==================================
        // 1. Extract physical boundaries
        // ==================================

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

            if (height < 0.15 ||
                height > 2.0) {

                continue;
            }

            if (std::hypot(p.x, p.y) > 75.0) {

                continue;
            }

            const int ix =
                static_cast<int>(
                    std::floor(
                        p.x / kCellSize
                    )
                );

            const int iy =
                static_cast<int>(
                    std::floor(
                        p.y / kCellSize
                    )
                );

            auto& cell = cells_[{ix, iy}];

            cell.sumX += p.x;
            cell.sumY += p.y;
            ++cell.count;

            ++result.candidatePoints;
        }

        // ==================================
        // 2. Build supported spatial nodes
        // ==================================

        for (const auto& entry : cells_) {

            const auto& cell = entry.second;

            if (cell.count < 2) {

                continue;
            }

            SpatialBoundaryPoint node;

            node.x = cell.sumX / cell.count;
            node.y = cell.sumY / cell.count;

            node.support = cell.count;

            node.confidence =
                std::min(

                    1.0f,

                    static_cast<float>(
                        cell.count
                    ) / 8.0f
                );

            nodes_.push_back(node);
        }

        result.occupiedCells = nodes_.size();

        if (nodes_.empty()) {

            return false;
        }

        // ==================================
        // 3. Find left and right seeds
        // ==================================

        const int leftSeed = findSeed(true);
        const int rightSeed = findSeed(false);

        std::vector<bool> claimed(
            nodes_.size(),
            false
        );

        // Reserve both seeds so a trace
        // cannot consume the opposite seed.

        if (leftSeed >= 0) {

            claimed[leftSeed] = true;
        }

        if (rightSeed >= 0) {

            claimed[rightSeed] = true;
        }

        // ==================================
        // 4. Trace each boundary separately
        // ==================================

        traceSide(
            leftSeed,
            claimed,
            result.left
        );

        traceSide(
            rightSeed,
            claimed,
            result.right
        );

        result.valid =
            result.left.valid &&
            result.right.valid;

        return result.valid;
    }

private:

    struct Cell
    {
        double sumX = 0.0;
        double sumY = 0.0;

        std::size_t count = 0;
    };

    std::map<
        std::pair<int, int>,
        Cell
    > cells_;

    std::vector<SpatialBoundaryPoint> nodes_;

    static double normalizeAngle(double angle)
    {
        return std::remainder(
            angle,
            2.0 * kPi
        );
    }

    int findSeed(bool left) const
    {
        int best = -1;

        double bestScore =
            std::numeric_limits<double>::max();

        for (std::size_t i = 0;
             i < nodes_.size();
             ++i) {

            const auto& node = nodes_[i];

            if (std::abs(node.x) > 2.5) {

                continue;
            }

            if (std::abs(node.y) < 2.5 ||
                std::abs(node.y) > 20.0) {

                continue;
            }

            if (left && node.y <= 0.0) {

                continue;
            }

            if (!left && node.y >= 0.0) {

                continue;
            }

            // Require neighbouring nodes
            // extending in the forward direction.
            // Reject isolated seed candidates.

            std::size_t neighbours = 0;

            for (const auto& other : nodes_) {

                const double dx =
                    other.x - node.x;

                const double dy =
                    other.y - node.y;

                if (dx > 0.3 &&
                    dx < 3.0 &&
                    std::abs(dy) < 1.5) {

                    ++neighbours;
                }
            }

            if (neighbours < 2) {

                continue;
            }

            const double score =

                2.0 * std::abs(node.x) +

                0.15 * std::abs(node.y) -

                0.5 * node.confidence;

            if (score < bestScore) {

                bestScore = score;

                best = static_cast<int>(i);
            }
        }

        return best;
    }

    void traceSide(
        int seed,
        std::vector<bool>& claimed,
        SpatialBoundaryTrace& result)
    {
        result = SpatialBoundaryTrace{};

        if (seed < 0) {

            result.stopReason = "NO_SEED";

            return;
        }

        std::vector<bool> visited(
            nodes_.size(),
            false
        );

        auto current = nodes_[seed];

        current.s = 0.0;

        result.points.push_back(current);

        visited[seed] = true;
        claimed[seed] = true;

        double heading = 0.0;

        result.stopReason = "POINT_LIMIT";

        constexpr double maxTurn =
            65.0 * kPi / 180.0;

        // ==================================
        // 5. Follow spatial continuity
        // ==================================

        while (result.points.size() <
               kMaxPoints) {

            int best = -1;

            double bestScore =
                std::numeric_limits<
                    double
                >::max();

            double bestHeading = heading;
            double bestDistance = 0.0;

            for (std::size_t i = 0;
                 i < nodes_.size();
                 ++i) {

                if (visited[i] ||
                    claimed[i]) {

                    continue;
                }

                const auto& node =
                    nodes_[i];

                const double dx =
                    node.x - current.x;

                const double dy =
                    node.y - current.y;

                const double distance =
                    std::hypot(dx, dy);

                if (distance < kMinLink ||
                    distance > kMaxLink) {

                    continue;
                }

                const double direction =
                    std::atan2(dy, dx);

                const double turn =
                    std::abs(
                        normalizeAngle(
                            direction - heading
                        )
                    );

                if (turn > maxTurn) {

                    continue;
                }

                // Reject obvious backward motion.

                const double forward =

                    dx * std::cos(heading) +

                    dy * std::sin(heading);

                if (forward < 0.25) {

                    continue;
                }

                // Prefer smooth, short and
                // well-supported connections.

                const double score =

                    1.1 * distance +

                    2.5 * turn -

                    0.35 * node.confidence;

                if (score < bestScore) {

                    bestScore = score;

                    best =
                        static_cast<int>(i);

                    bestHeading = direction;

                    bestDistance = distance;
                }
            }

            if (best < 0) {

                result.stopReason =
                    "NO_SPATIAL_CONTINUATION";

                break;
            }

            if (result.length +
                bestDistance > kMaxLength) {

                result.stopReason =
                    "DISTANCE_LIMIT";

                break;
            }

            visited[best] = true;
            claimed[best] = true;

            current = nodes_[best];

            result.length += bestDistance;

            current.s = result.length;

            result.points.push_back(
                current
            );

            // Update local boundary tangent.

            heading = normalizeAngle(

                heading +

                0.70 * normalizeAngle(

                    bestHeading -
                    heading
                )
            );
        }

        result.valid =

            result.points.size() >= 4 &&

            result.length >= 2.0;
    }
};
