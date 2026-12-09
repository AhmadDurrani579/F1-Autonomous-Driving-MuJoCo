#include "PointCloudConverter.h"

#include <cmath>
#include <cstdint>

bool PointCloudConverter::convert(
    const LiDARData& measurement,
    PointCloud& output)
{
    // ==========================================
    // Clear previous point cloud.
    // Retain allocated memory for reuse.
    // ==========================================

    output.clear();

    output.header = pcl::PCLHeader{};

    output.width = 0;
    output.height = 1;
    output.is_dense = true;

    // ==========================================
    // Validate LiDAR measurement
    // ==========================================

    if (!measurement.valid ||
        measurement.sequence == 0 ||
        !std::isfinite(measurement.timestamp) ||
        measurement.timestamp < 0.0) {

        return false;
    }

    if (measurement.points.size() !=
            measurement.validPoints ||
        measurement.validPoints >
            measurement.totalRays) {

        return false;
    }

    // ==========================================
    // Reserve memory for valid points
    // ==========================================

    output.points.reserve(
        measurement.points.size()
    );

    // ==========================================
    // Convert custom LiDAR points into PCL
    // ==========================================

    for (const auto& point : measurement.points) {

        // Reject invalid coordinates and ranges.

        if (!std::isfinite(point.x) ||
            !std::isfinite(point.y) ||
            !std::isfinite(point.z) ||
            !std::isfinite(point.range) ||
            point.range <= 0.0f) {

            continue;
        }

        // Preserve original sensor coordinates.

        output.points.emplace_back(
            point.x,
            point.y,
            point.z
        );
    }

    // ==========================================
    // Configure PCL metadata
    // ==========================================

    output.width =
        static_cast<std::uint32_t>(
            output.points.size()
        );

    // Unorganized point cloud.

    output.height = 1;

    // All retained XYZ coordinates are finite.

    output.is_dense = true;

    output.header.frame_id =
        measurement.frameId;

    output.header.seq =
        static_cast<std::uint32_t>(
            measurement.sequence
        );

    // PCL timestamps use microseconds.
    // Preserve simulation time, not wall time.

    output.header.stamp =
        static_cast<std::uint64_t>(
            measurement.timestamp * 1000000.0
        );

    return true;
}
