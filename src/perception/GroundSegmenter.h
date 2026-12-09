#pragma once

#include "PointCloudConverter.h"

#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/ModelCoefficients.h>
#include <pcl/PointIndices.h>

#include <cstddef>

struct GroundConfig
{
    double distanceThreshold = 0.10;

    int maxIterations = 100;

    double probability = 0.99;

    double maxGroundAngleDeg = 10.0;

    std::size_t minGroundPoints = 100;

    double minGroundRatio = 0.20;

    double minGroundHeight = -2.0;

    double maxGroundHeight = -0.3;
};

struct GroundStatistics
{
    std::size_t inputPoints = 0;
    std::size_t groundPoints = 0;
    std::size_t nonGroundPoints = 0;

    double groundPercentage = 0.0;
    double processingTimeMs = 0.0;

    double planeA = 0.0;
    double planeB = 0.0;
    double planeC = 0.0;
    double planeD = 0.0;

    bool groundDetected = false;
};

class GroundSegmenter
{
public:

    using PointT = PointCloudConverter::PointT;

    using PointCloud =
        PointCloudConverter::PointCloud;

    bool initialize(const GroundConfig& config);

    bool segment(
        const PointCloud::ConstPtr& input,
        PointCloud& groundCloud,
        PointCloud& nonGroundCloud
    );

    const GroundConfig& config() const;

    const GroundStatistics& statistics() const;

    bool isInitialized() const;

private:

    bool initialized_ = false;

    GroundConfig config_;

    GroundStatistics statistics_;

    pcl::SACSegmentation<PointT> segmentation_;

    pcl::ExtractIndices<PointT> extractor_;

    pcl::PointIndices::Ptr inliers_ =
        pcl::make_shared<pcl::PointIndices>();

    pcl::ModelCoefficients coefficients_;
};