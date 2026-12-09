#include "VoxelFilter.h"

#include <chrono>
#include <cmath>

// ==============================================
// Initialize voxel filter
// ==============================================

bool VoxelFilter::initialize(
    const VoxelConfig& config)
{
    initialized_ = false;

    statistics_ = VoxelStatistics{};

    // Validate voxel dimensions.

    if (!std::isfinite(config.leafSizeX) ||
        !std::isfinite(config.leafSizeY) ||
        !std::isfinite(config.leafSizeZ) ||
        config.leafSizeX <= 0.0f ||
        config.leafSizeY <= 0.0f ||
        config.leafSizeZ <= 0.0f) {

        return false;
    }

    config_ = config;

    // Configure the existing PCL algorithm.

    voxelGrid_.setLeafSize(
        config_.leafSizeX,
        config_.leafSizeY,
        config_.leafSizeZ
    );

    initialized_ = true;

    return true;
}

// ==============================================
// Apply voxel downsampling
// ==============================================

bool VoxelFilter::filter(
    const PointCloud::ConstPtr& input,
    PointCloud& output)
{
    statistics_ = VoxelStatistics{};

    // Prevent input and output aliasing.

    if (input && input.get() == &output) {
        return false;
    }

    output.clear();

    output.header = pcl::PCLHeader{};
    output.width = 0;
    output.height = 1;
    output.is_dense = true;

    // Validate filter state and input.

    if (!initialized_ || !input) {
        return false;
    }

    const auto startTime =
        std::chrono::steady_clock::now();

    statistics_.inputPoints = input->size();

    // Preserve original scan metadata.

    output.header = input->header;

    if (!input->empty()) {

        // Provide the ROI-filtered point cloud.

        voxelGrid_.setInputCloud(input);

        // Execute the PCL downsampling algorithm.

        voxelGrid_.filter(output);

        // Release the retained input reference.

        voxelGrid_.setInputCloud(
            PointCloud::ConstPtr{}
        );
    }

    // Preserve the original coordinate frame
    // and scan timestamp.

    output.header = input->header;

    // Calculate processing statistics.

    statistics_.outputPoints = output.size();

    statistics_.removedPoints =
        statistics_.inputPoints -
        statistics_.outputPoints;

    if (statistics_.inputPoints > 0) {

        statistics_.reductionPercentage =
            100.0 *
            static_cast<double>(
                statistics_.removedPoints
            ) /
            static_cast<double>(
                statistics_.inputPoints
            );
    }

    const auto endTime =
        std::chrono::steady_clock::now();

    statistics_.processingTimeMs =
        std::chrono::duration<double, std::milli>(
            endTime - startTime
        ).count();

    return true;
}

// ==============================================
// Configuration
// ==============================================

const VoxelConfig& VoxelFilter::config() const
{
    return config_;
}

// ==============================================
// Statistics
// ==============================================

const VoxelStatistics& VoxelFilter::statistics() const
{
    return statistics_;
}

// ==============================================
// Initialization status
// ==============================================

bool VoxelFilter::isInitialized() const
{
    return initialized_;
}