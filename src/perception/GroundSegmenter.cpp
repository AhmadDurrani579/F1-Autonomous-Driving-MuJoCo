#include "GroundSegmenter.h"

#include <Eigen/Core>

#include <chrono>
#include <cmath>
#include <algorithm>

// ==============================================
// Initialize ground segmentation
// ==============================================

bool GroundSegmenter::initialize(
    const GroundConfig& config)
{
    initialized_ = false;

    statistics_ = GroundStatistics{};

    // Validate configuration.

    if (!std::isfinite(config.distanceThreshold) ||
        config.distanceThreshold <= 0.0 ||
        config.maxIterations <= 0 ||
        !std::isfinite(config.probability) ||
        config.probability <= 0.0 ||
        config.probability >= 1.0 ||
        !std::isfinite(config.maxGroundAngleDeg) ||
        config.maxGroundAngleDeg <= 0.0 ||
        config.maxGroundAngleDeg >= 90.0 ||
        config.minGroundPoints < 3 ||
        !std::isfinite(config.minGroundRatio) ||
        config.minGroundRatio <= 0.0 ||
        config.minGroundRatio > 1.0 ||
        !std::isfinite(config.minGroundHeight) ||
        !std::isfinite(config.maxGroundHeight) ||
        config.minGroundHeight >=
            config.maxGroundHeight ||
        config.maxGroundHeight >= 0.0) {

        return false;
    }

    config_ = config;

    // Convert degrees to radians.

    constexpr double pi =
        3.14159265358979323846;

    const double angleRad =
        config_.maxGroundAngleDeg * pi / 180.0;

    // Configure PCL RANSAC.

    segmentation_.setOptimizeCoefficients(true);

    segmentation_.setModelType(
        pcl::SACMODEL_PERPENDICULAR_PLANE
    );

    segmentation_.setMethodType(
        pcl::SAC_RANSAC
    );

    segmentation_.setAxis(
        Eigen::Vector3f(0.0f, 0.0f, 1.0f)
    );

    segmentation_.setEpsAngle(angleRad);

    segmentation_.setDistanceThreshold(
        config_.distanceThreshold
    );

    segmentation_.setMaxIterations(
        config_.maxIterations
    );

    segmentation_.setProbability(
        config_.probability
    );

    extractor_.setKeepOrganized(false);

    initialized_ = true;

    return true;
}

// ==============================================
// Segment ground and non-ground points
// ==============================================

bool GroundSegmenter::segment(
    const PointCloud::ConstPtr& input,
    PointCloud& groundCloud,
    PointCloud& nonGroundCloud)
{
    statistics_ = GroundStatistics{};

    // Prevent input/output aliasing.

    if (&groundCloud == &nonGroundCloud ||
        (input &&
         (input.get() == &groundCloud ||
          input.get() == &nonGroundCloud))) {

        return false;
    }

    const auto clearCloud = [](PointCloud& cloud)
    {
        cloud.clear();

        cloud.header = pcl::PCLHeader{};

        cloud.width = 0;
        cloud.height = 1;
        cloud.is_dense = true;
    };

    clearCloud(groundCloud);
    clearCloud(nonGroundCloud);

    inliers_->indices.clear();

    coefficients_.values.clear();

    if (!initialized_ || !input) {
        return false;
    }

    using Clock = std::chrono::steady_clock;

    const auto startTime = Clock::now();

    statistics_.inputPoints = input->size();

    groundCloud.header = input->header;
    nonGroundCloud.header = input->header;

    // Finalize processing statistics.

    const auto finish = [&]()
    {
        statistics_.groundPoints =
            groundCloud.size();

        statistics_.nonGroundPoints =
            nonGroundCloud.size();

        if (statistics_.inputPoints > 0) {

            statistics_.groundPercentage =
                100.0 *
                static_cast<double>(
                    statistics_.groundPoints
                ) /
                static_cast<double>(
                    statistics_.inputPoints
                );
        }

        statistics_.processingTimeMs =
            std::chrono::duration<double, std::milli>(
                Clock::now() - startTime
            ).count();
    };

    // Insufficient points for plane estimation.
    // Preserve all points as non-ground.

    if (input->size() < config_.minGroundPoints) {

        nonGroundCloud = *input;

        finish();

        return true;
    }

    // ==========================================
    // Stage 1: Detect ground plane using PCL
    // ==========================================

    segmentation_.setInputCloud(input);

    segmentation_.segment(
        *inliers_,
        coefficients_
    );

    segmentation_.setInputCloud(
        PointCloud::ConstPtr{}
    );

    // ==========================================
    // Stage 2: Validate estimated ground plane
    // ==========================================

    const double groundRatio =
        static_cast<double>(
            inliers_->indices.size()
        ) /
        static_cast<double>(input->size());

    bool validPlane =
        inliers_->indices.size() >=
            config_.minGroundPoints &&
        groundRatio >= config_.minGroundRatio &&
        coefficients_.values.size() == 4;

    if (validPlane) {

        const double a = coefficients_.values[0];
        const double b = coefficients_.values[1];
        const double c = coefficients_.values[2];
        const double d = coefficients_.values[3];

        constexpr double pi =
            3.14159265358979323846;

        const double norm =
            std::sqrt(a * a + b * b + c * c);

        validPlane =
            std::isfinite(norm) &&
            std::isfinite(d) &&
            norm > 1e-6 &&
            std::abs(c) > 1e-6;

        if (validPlane) {

            // Angle between plane normal
            // and sensor-local vertical axis.

            const double angleDeg =
                std::acos(
                    std::clamp(
                        std::abs(c) / norm,
                        0.0,
                        1.0
                    )
                ) * 180.0 / pi;

            // Estimated plane height beneath
            // the LiDAR coordinate origin.

            const double groundHeight = -d / c;

            validPlane =
                angleDeg <= config_.maxGroundAngleDeg &&
                groundHeight >= config_.minGroundHeight &&
                groundHeight <= config_.maxGroundHeight;

            if (validPlane) {

                statistics_.planeA = a;
                statistics_.planeB = b;
                statistics_.planeC = c;
                statistics_.planeD = d;
            }
        }
    }

    // No reliable ground plane was detected.
    // Do not discard potentially important points.

    if (!validPlane) {

        nonGroundCloud = *input;

        finish();

        return true;
    }

    // ==========================================
    // Stage 3: Extract ground points
    // ==========================================

    extractor_.setInputCloud(input);

    extractor_.setIndices(inliers_);

    extractor_.setNegative(false);

    extractor_.filter(groundCloud);

    // ==========================================
    // Stage 4: Extract non-ground points
    // ==========================================

    extractor_.setNegative(true);

    extractor_.filter(nonGroundCloud);

    extractor_.setInputCloud(
        PointCloud::ConstPtr{}
    );

    // Preserve original scan metadata.

    groundCloud.header = input->header;

    nonGroundCloud.header = input->header;

    statistics_.groundDetected = true;

    finish();

    return true;
}

// ==============================================
// Configuration
// ==============================================

const GroundConfig& GroundSegmenter::config() const
{
    return config_;
}

// ==============================================
// Processing statistics
// ==============================================

const GroundStatistics&
GroundSegmenter::statistics() const
{
    return statistics_;
}

// ==============================================
// Initialization status
// ==============================================

bool GroundSegmenter::isInitialized() const
{
    return initialized_;
}