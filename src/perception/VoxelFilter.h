#pragma once

#include "PointCloudConverter.h"

#include <pcl/filters/voxel_grid.h>

#include <cstddef>

struct VoxelConfig
{
    float leafSizeX = 0.2f;
    float leafSizeY = 0.2f;
    float leafSizeZ = 0.2f;
};

struct VoxelStatistics
{
    std::size_t inputPoints = 0;
    std::size_t outputPoints = 0;
    std::size_t removedPoints = 0;

    double reductionPercentage = 0.0;
    double processingTimeMs = 0.0;
};

class VoxelFilter
{
public:

    using PointT = PointCloudConverter::PointT;
    using PointCloud = PointCloudConverter::PointCloud;

    bool initialize(const VoxelConfig& config);

    bool filter(
        const PointCloud::ConstPtr& input,
        PointCloud& output
    );

    const VoxelConfig& config() const;

    const VoxelStatistics& statistics() const;

    bool isInitialized() const;

private:

    bool initialized_ = false;

    VoxelConfig config_;

    VoxelStatistics statistics_;

    pcl::VoxelGrid<PointT> voxelGrid_;
};