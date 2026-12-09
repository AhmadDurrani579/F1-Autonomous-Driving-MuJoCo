#include "ROIFilter.h"

#include <Eigen/Core>

#include <chrono>
#include <cmath>

// ==============================================
// Initialize ROI filtering
// ==============================================

bool ROIFilter::initialize(const ROIConfig& config)
{
    initialized_ = false;

    statistics_ = ROIStatistics{};

    // Validate finite boundaries.

    if (!std::isfinite(config.minX) ||
        !std::isfinite(config.maxX) ||
        !std::isfinite(config.minY) ||
        !std::isfinite(config.maxY) ||
        !std::isfinite(config.minZ) ||
        !std::isfinite(config.maxZ)) {

        return false;
    }

    // Validate minimum and maximum boundaries.

    if (config.minX >= config.maxX ||
        config.minY >= config.maxY ||
        config.minZ >= config.maxZ) {

        return false;
    }

    config_ = config;

    // Configure minimum XYZ boundaries.

    cropBox_.setMin(
        Eigen::Vector4f(
            config_.minX,
            config_.minY,
            config_.minZ,
            1.0f
        )
    );

    // Configure maximum XYZ boundaries.

    cropBox_.setMax(
        Eigen::Vector4f(
            config_.maxX,
            config_.maxY,
            config_.maxZ,
            1.0f
        )
    );

    // Retain points inside the ROI.

    cropBox_.setNegative(false);

    // Produce an unorganized point cloud.

    cropBox_.setKeepOrganized(false);

    initialized_ = true;

    return true;
}

// ==============================================
// Apply ROI filtering
// ==============================================

bool ROIFilter::filter(
    const PointCloud::ConstPtr& input,
    PointCloud& output)
{
    statistics_ = ROIStatistics{};

    // Prevent input and output aliasing.

    if (input && input.get() == &output) {
        return false;
    }

    output.clear();

    output.header = pcl::PCLHeader{};
    output.width = 0;
    output.height = 1;
    output.is_dense = true;

    if (!initialized_ || !input) {
        return false;
    }

    const auto startTime =
        std::chrono::steady_clock::now();

    statistics_.inputPoints =
        input->size();

    // Preserve scan metadata.

    output.header = input->header;

    // An empty scan is a valid empty result.

    if (!input->empty()) {

        cropBox_.setInputCloud(input);

        cropBox_.filter(output);

        // Release the retained input reference.

        cropBox_.setInputCloud(
            PointCloud::ConstPtr{}
        );
    }

    // Preserve original sensor frame and timestamp.

    output.header = input->header;

    output.width =
        static_cast<std::uint32_t>(
            output.size()
        );

    output.height = 1;

    statistics_.retainedPoints =
        output.size();

    statistics_.rejectedPoints =
        statistics_.inputPoints -
        statistics_.retainedPoints;

    const auto endTime =
        std::chrono::steady_clock::now();

    statistics_.processingTimeMs =
        std::chrono::duration<double, std::milli>(
            endTime - startTime
        ).count();

    return true;
}

// ==============================================
// Configuration interface
// ==============================================

const ROIConfig& ROIFilter::config() const
{
    return config_;
}

// ==============================================
// Processing statistics
// ==============================================

const ROIStatistics& ROIFilter::statistics() const
{
    return statistics_;
}

// ==============================================
// Initialization status
// ==============================================

bool ROIFilter::isInitialized() const
{
    return initialized_;
}
