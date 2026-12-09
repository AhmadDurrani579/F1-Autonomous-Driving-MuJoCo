#pragma once

#include "PointCloudConverter.h"
#include "ROIFilter.h"
#include "VoxelFilter.h"
#include "GroundSegmenter.h"
#include <cstddef>
#include <cstdint>

struct PerceptionConfig
{
    ROIConfig roi;
    VoxelConfig voxel;
    GroundConfig ground;
};

struct PerceptionStatistics
{
    std::size_t inputPoints = 0;
    std::size_t convertedPoints = 0;
    std::size_t roiPoints = 0;
    std::size_t voxelPoints = 0;

    // Ground segmentation statistics.

    std::size_t groundPoints = 0;
    std::size_t nonGroundPoints = 0;

    double groundPercentage = 0.0;

    bool groundDetected = false;

    // Processing latency.

    double conversionTimeMs = 0.0;
    double roiTimeMs = 0.0;
    double voxelTimeMs = 0.0;
    double groundTimeMs = 0.0;
    double totalTimeMs = 0.0;

    // Original scan metadata.

    double timestamp = 0.0;
    std::uint64_t sequence = 0;

    bool valid = false;
};
class LiDARPerception
{
public:

    using PointCloud = PointCloudConverter::PointCloud;

    LiDARPerception();

    bool initialize(const PerceptionConfig& config);

    bool process(const LiDARData& measurement);

    void reset();

    bool isInitialized() const;

    const PointCloud& getRawCloud() const;

    const PointCloud& getROICloud() const;

    const PointCloud& getFilteredCloud() const;

    const PerceptionStatistics& statistics() const;

    const PointCloud& getGroundCloud() const;

    const PointCloud& getNonGroundCloud() const;

private:

    bool initialized_ = false;

    PerceptionConfig config_;

    PerceptionStatistics statistics_;

    ROIFilter roiFilter_;

    VoxelFilter voxelFilter_;

    PointCloud::Ptr rawCloud_;

    PointCloud::Ptr roiCloud_;

    PointCloud::Ptr filteredCloud_;

    GroundSegmenter groundSegmenter_;

    PointCloud::Ptr groundCloud_;

    PointCloud::Ptr nonGroundCloud_;
    
};