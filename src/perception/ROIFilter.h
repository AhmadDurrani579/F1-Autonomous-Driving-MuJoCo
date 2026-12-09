#pragma once

#include "PointCloudConverter.h"

#include <pcl/filters/crop_box.h>

#include <cstddef>

struct ROIConfig
{
    float minX = -20.0f;
    float maxX = 100.0f;

    float minY = -20.0f;
    float maxY = 20.0f;

    float minZ = -3.0f;
    float maxZ = 5.0f;
};

struct ROIStatistics
{
    std::size_t inputPoints = 0;
    std::size_t retainedPoints = 0;
    std::size_t rejectedPoints = 0;

    double processingTimeMs = 0.0;
};

class ROIFilter
{
public:

    using PointT = PointCloudConverter::PointT;
    using PointCloud = PointCloudConverter::PointCloud;

    bool initialize(const ROIConfig& config);

    bool filter(
        const PointCloud::ConstPtr& input,
        PointCloud& output
    );

    const ROIConfig& config() const;

    const ROIStatistics& statistics() const;

    bool isInitialized() const;

private:

    bool initialized_ = false;

    ROIConfig config_;

    ROIStatistics statistics_;

    pcl::CropBox<PointT> cropBox_;
};
