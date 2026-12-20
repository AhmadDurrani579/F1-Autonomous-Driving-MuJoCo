#pragma once

#include "WorldObstacleSnapshot.h"

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <type_traits>
#include <utility>

namespace f1 {

class PCLWorldObstacleAdapter {
    template<class C, class = void>
    struct HasExtendedFragment : std::false_type {};
    template<class C>
    struct HasExtendedFragment<C, std::void_t<decltype(std::declval<const C&>().extendedFragment)>>
        : std::true_type {};

public:

    template<typename ClusterContainer>
    bool build(

        const ClusterContainer& clusters,

        const ObstacleScanPose& pose,

        double scanTimestamp,

        std::uint64_t scanSequence,

        bool perceptionValid,

        bool clusteringValid,

        WorldObstacleSnapshot& output

    ) const noexcept {

        output.clear();

        const auto start =
            std::chrono::steady_clock::now();

        // Validate the entire source scan.

        if (!perceptionValid ||
            !clusteringValid ||
            !pose.isValid() ||

            scanSequence == 0 ||
            scanSequence != pose.sequence ||

            !std::isfinite(scanTimestamp) ||

            std::abs(
                scanTimestamp - pose.timestamp
            ) > 1e-9) {

            return false;
        }

        output.timestamp = scanTimestamp;
        output.scanSequence = scanSequence;

        output.inputClusterCount =
            clusters.size();

        // Convert every available PCL cluster.
        // Do not apply visualization limits.

        for (const auto& cluster : clusters) {

            if (output.obstacleCount >=
                WorldObstacleSnapshot::kMaxObstacles) {

                ++output.overflowCount;

                continue;
            }

            LocalObstacleBounds bounds{};

            bounds.id =
                static_cast<std::uint32_t>(
                    cluster.id
                );

            bounds.minimum = {

                static_cast<double>(
                    cluster.minPoint.x()
                ),

                static_cast<double>(
                    cluster.minPoint.y()
                ),

                static_cast<double>(
                    cluster.minPoint.z()
                )
            };

            bounds.maximum = {

                static_cast<double>(
                    cluster.maxPoint.x()
                ),

                static_cast<double>(
                    cluster.maxPoint.y()
                ),

                static_cast<double>(
                    cluster.maxPoint.z()
                )
            };

            bounds.pointCount =
                static_cast<std::size_t>(
                    cluster.pointCount
                );

            if constexpr (HasExtendedFragment<
                std::decay_t<decltype(cluster)>>::value) {
                bounds.extendedFragment = cluster.extendedFragment;
            }

            const auto obstacle =
                generator_.generate(

                    bounds,

                    pose,

                    scanTimestamp,

                    scanSequence
                );

            if (!obstacle.valid) {

                ++output.rejectedCount;

                continue;
            }

            output.obstacles[
                output.obstacleCount++
            ] = obstacle;
        }

        output.valid = true;

        // A valid scan is not necessarily complete.

        output.complete =

            output.rejectedCount == 0 &&

            output.overflowCount == 0 &&

            output.obstacleCount ==
                output.inputClusterCount;

        const auto finish =
            std::chrono::steady_clock::now();

        output.processingMs =
            std::chrono::duration<
                double,
                std::milli
            >(finish - start).count();

        return output.valid;
    }

private:

    WorldObstacleGenerator generator_;
};

}  // namespace f1
