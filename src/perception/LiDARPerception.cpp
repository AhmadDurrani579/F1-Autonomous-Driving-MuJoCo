#include "LiDARPerception.h"

#include <chrono>

// ==============================================
// Constructor
// ==============================================

LiDARPerception::LiDARPerception()
    : rawCloud_(pcl::make_shared<PointCloud>()),
      roiCloud_(pcl::make_shared<PointCloud>()),
      filteredCloud_(pcl::make_shared<PointCloud>()),
      groundCloud_(pcl::make_shared<PointCloud>()),
      nonGroundCloud_(pcl::make_shared<PointCloud>())
{
}

// ==============================================
// Initialize perception pipeline
// ==============================================

bool LiDARPerception::initialize(
    const PerceptionConfig& config)
{
    initialized_ = false;

    reset();

    if (!roiFilter_.initialize(config.roi)) {
        return false;
    }

    if (!voxelFilter_.initialize(config.voxel)) {
        return false;
    }

    if (!groundSegmenter_.initialize(config.ground)) {
        return false;
    }

    config_ = config;

    initialized_ = true;

    return true;
}

// ==============================================
// Process LiDAR measurement
// ==============================================

bool LiDARPerception::process(
    const LiDARData& measurement)
{
    // Clear results from the previous scan.

    reset();

    // Validate initialization.

    if (!initialized_) {
        return false;
    }

    using Clock = std::chrono::steady_clock;

    const auto startTime = Clock::now();

    // Record original point count.

    statistics_.inputPoints =
        measurement.points.size();

    // ==========================================
    // Stage 1: Point cloud conversion
    // ==========================================

    const auto conversionStart = Clock::now();

    if (!PointCloudConverter::convert(
            measurement,
            *rawCloud_)) {

        reset();

        return false;
    }

    statistics_.convertedPoints =
        rawCloud_->size();

    statistics_.conversionTimeMs =
        std::chrono::duration<double, std::milli>(
            Clock::now() - conversionStart
        ).count();

    // ==========================================
    // Stage 2: ROI filtering
    // ==========================================

    if (!roiFilter_.filter(
            rawCloud_,
            *roiCloud_)) {

        reset();

        return false;
    }

    statistics_.roiPoints =
        roiCloud_->size();

    statistics_.roiTimeMs =
        roiFilter_.statistics().processingTimeMs;

    // ==========================================
    // Stage 3: Voxel grid downsampling
    // ==========================================

    if (!voxelFilter_.filter(
            roiCloud_,
            *filteredCloud_)) {

        reset();

        return false;
    }

    statistics_.voxelPoints =
        filteredCloud_->size();

    statistics_.voxelTimeMs =
        voxelFilter_.statistics().processingTimeMs;

    
    // ==============================================
    // Stage 4: Ground segmentation
    // ==============================================

    if (!groundSegmenter_.segment(
            filteredCloud_,
            *groundCloud_,
            *nonGroundCloud_)) {

        reset();

        return false;
    }

    const auto& groundStats =
        groundSegmenter_.statistics();

    statistics_.groundPoints =
        groundStats.groundPoints;

    statistics_.nonGroundPoints =
        groundStats.nonGroundPoints;

    statistics_.groundPercentage =
        groundStats.groundPercentage;

    statistics_.groundDetected =
        groundStats.groundDetected;

    statistics_.groundTimeMs =
        groundStats.processingTimeMs;

    // ==========================================
    // Preserve original LiDAR scan metadata
    // ==========================================

    statistics_.timestamp =
        measurement.timestamp;

    statistics_.sequence =
        measurement.sequence;

    // ==========================================
    // Calculate total processing latency
    // ==========================================

    statistics_.totalTimeMs =
        std::chrono::duration<double, std::milli>(
            Clock::now() - startTime
        ).count();

    // Mark perception result as valid.

    statistics_.valid = true;

    return true;
}

// ==============================================
// Reset perception results
// ==============================================

void LiDARPerception::reset()
{
    const auto clearCloud = [](PointCloud& cloud)
    {
        cloud.clear();

        cloud.header = pcl::PCLHeader{};

        cloud.width = 0;
        cloud.height = 1;

        cloud.is_dense = true;
    };

    clearCloud(*rawCloud_);
    clearCloud(*roiCloud_);
    clearCloud(*filteredCloud_);
    clearCloud(*groundCloud_);
    clearCloud(*nonGroundCloud_);

    statistics_ = PerceptionStatistics{};
}

// ==============================================
// Initialization status
// ==============================================

bool LiDARPerception::isInitialized() const
{
    return initialized_;
}

// ==============================================
// Return converted raw point cloud
// ==============================================

const LiDARPerception::PointCloud&
LiDARPerception::getRawCloud() const
{
    return *rawCloud_;
}

// ==============================================
// Return ROI-filtered point cloud
// ==============================================

const LiDARPerception::PointCloud&
LiDARPerception::getROICloud() const
{
    return *roiCloud_;
}

// ==============================================
// Return voxel-downsampled point cloud
// ==============================================

const LiDARPerception::PointCloud&
LiDARPerception::getFilteredCloud() const
{
    return *filteredCloud_;
}

// ==============================================
// Return perception statistics
// ==============================================

const PerceptionStatistics&
LiDARPerception::statistics() const
{
    return statistics_;
}

const LiDARPerception::PointCloud&
LiDARPerception::getGroundCloud() const
{
    return *groundCloud_;
}

const LiDARPerception::PointCloud&
LiDARPerception::getNonGroundCloud() const
{
    return *nonGroundCloud_;
}