#include "LiDARVisualizer.h"

#include <algorithm>
#include <cmath>

// ==============================================
// Initialization
// ==============================================

bool LiDARVisualizer::initialize(
    const LiDARConfig& config)
{
    reset();

    std::string error;

    if (!config.enabled ||
        !config.validate(error)) {

        return false;
    }

    enabled_ = config.visualization.enabled;

    pointSize_ = std::clamp(
        static_cast<float>(
            config.visualization.pointSize
        ),
        1.0f,
        5.0f
    );

    minRange_ = static_cast<float>(
        config.range.minM
    );

    maxRange_ = static_cast<float>(
        config.range.maxM
    );

    if (!std::isfinite(minRange_) ||
        !std::isfinite(maxRange_) ||
        maxRange_ <= minRange_) {

        return false;
    }

    if (config.visualization.colorMode == "range") {

        colorMode_ = LiDARColorMode::Range;

    } else if (
        config.visualization.colorMode == "height") {

        colorMode_ = LiDARColorMode::Height;

    } else {

        return false;
    }

    renderPoints_.reserve(
        config.scanning.rayCount()
    );

    initialized_ = true;

    return true;
}

// ==============================================
// Reset
// ==============================================

void LiDARVisualizer::reset()
{
    initialized_ = false;

    enabled_ = true;

    pointSize_ = 2.0f;

    colorMode_ = LiDARColorMode::Range;

    minRange_ = 0.5f;
    maxRange_ = 200.0f;

    minHeight_ = -2.0f;
    maxHeight_ = 10.0f;

    sequence_ = 0;
    timestamp_ = 0.0;

    renderPoints_.clear();
}

// ==============================================
// Visualization controls
// ==============================================

void LiDARVisualizer::setEnabled(bool enabled)
{
    enabled_ = enabled;
}

bool LiDARVisualizer::isEnabled() const
{
    return initialized_ && enabled_;
}

void LiDARVisualizer::setPointSize(float size)
{
    if (!std::isfinite(size)) {
        return;
    }

    pointSize_ = std::clamp(
        size,
        1.0f,
        5.0f
    );
}

float LiDARVisualizer::pointSize() const
{
    return pointSize_;
}

void LiDARVisualizer::setColorMode(
    LiDARColorMode mode)
{
    colorMode_ = mode;
}

LiDARColorMode LiDARVisualizer::colorMode() const
{
    return colorMode_;
}

// ==============================================
// Rendering data interfaces
// ==============================================

const std::vector<LiDARRenderPoint>&
LiDARVisualizer::renderPoints() const
{
    return renderPoints_;
}

std::size_t LiDARVisualizer::pointCount() const
{
    return renderPoints_.size();
}

std::uint64_t LiDARVisualizer::sequence() const
{
    return sequence_;
}

double LiDARVisualizer::timestamp() const
{
    return timestamp_;
}

// ==============================================
// Colour mapping
//
// 0.00 = Red
// 0.25 = Yellow
// 0.50 = Green
// 0.75 = Cyan
// 1.00 = Blue
// ==============================================

std::array<float, 4>
LiDARVisualizer::colorMap(
    float normalizedValue)
{
    if (!std::isfinite(normalizedValue)) {

        return {
            1.0f,
            1.0f,
            1.0f,
            1.0f
        };
    }

    const float t = std::clamp(
        normalizedValue,
        0.0f,
        1.0f
    );

    float r = 0.0f;
    float g = 0.0f;
    float b = 0.0f;

    if (t <= 0.25f) {

        // Red -> Yellow

        r = 1.0f;
        g = 4.0f * t;
        b = 0.0f;

    } else if (t <= 0.50f) {

        // Yellow -> Green

        r = 2.0f - 4.0f * t;
        g = 1.0f;
        b = 0.0f;

    } else if (t <= 0.75f) {

        // Green -> Cyan

        r = 0.0f;
        g = 1.0f;
        b = 4.0f * t - 2.0f;

    } else {

        // Cyan -> Blue

        r = 0.0f;
        g = 4.0f - 4.0f * t;
        b = 1.0f;
    }

    return {
        std::clamp(r, 0.0f, 1.0f),
        std::clamp(g, 0.0f, 1.0f),
        std::clamp(b, 0.0f, 1.0f),
        1.0f
    };
}

// ==============================================
// Range-based colour
// ==============================================

std::array<float, 4>
LiDARVisualizer::rangeColor(float range) const
{
    const float rangeSpan =
        maxRange_ - minRange_;

    if (rangeSpan <= 0.0f) {

        return {
            1.0f,
            1.0f,
            1.0f,
            1.0f
        };
    }

    const float normalizedRange =
        (range - minRange_) / rangeSpan;

    return colorMap(normalizedRange);
}

// ==============================================
// Height-based colour
// ==============================================

std::array<float, 4>
LiDARVisualizer::heightColor(float height) const
{
    const float heightSpan =
        maxHeight_ - minHeight_;

    if (heightSpan <= 0.0f) {

        return {
            1.0f,
            1.0f,
            1.0f,
            1.0f
        };
    }

    const float normalizedHeight =
        (height - minHeight_) / heightSpan;

    return colorMap(normalizedHeight);
}

// ==============================================
// Local-to-world coordinate transformation
//
// P_world = R_world_lidar * P_lidar + T
//
// Rotation matrix is stored in row-major order.
// ==============================================

LiDARRenderPoint
LiDARVisualizer::transformPoint(
    const LiDARPoint& point,
    const LiDARScanPose& pose) const
{
    LiDARRenderPoint result;

    const auto& R = pose.rotation;
    const auto& T = pose.position;

    const double x =
        static_cast<double>(point.x);

    const double y =
        static_cast<double>(point.y);

    const double z =
        static_cast<double>(point.z);

    // World X

    result.x = static_cast<float>(

        R[0] * x +
        R[1] * y +
        R[2] * z +
        T[0]
    );

    // World Y

    result.y = static_cast<float>(

        R[3] * x +
        R[4] * y +
        R[5] * z +
        T[1]
    );

    // World Z

    result.z = static_cast<float>(

        R[6] * x +
        R[7] * y +
        R[8] * z +
        T[2]
    );

    // ==========================================
    // Assign rendering colour
    // ==========================================

    switch (colorMode_) {

        case LiDARColorMode::Range:

            result.color =
                rangeColor(point.range);

            break;

        case LiDARColorMode::Height:

            result.color =
                heightColor(result.z);

            break;
    }

    return result;
}

// ==============================================
// Update visualization buffer
// ==============================================

bool LiDARVisualizer::update(
    const LiDARData& measurement,
    const LiDARScanPose& pose)
{
    // ==========================================
    // Validate initialization
    // ==========================================

    if (!initialized_) {
        return false;
    }

    // Remove previous scan while retaining
    // allocated vector capacity.

    renderPoints_.clear();

    sequence_ = 0;
    timestamp_ = 0.0;

    // ==========================================
    // Validate measurement
    // ==========================================

    if (!measurement.valid ||
        !pose.valid ||
        measurement.sequence == 0) {

        return false;
    }

    if (!std::isfinite(measurement.timestamp) ||
        !std::isfinite(pose.timestamp)) {

        return false;
    }

    // ==========================================
    // Verify measurement and pose synchronization
    // ==========================================

    constexpr double timestampTolerance = 1e-9;

    if (std::abs(
            measurement.timestamp -
            pose.timestamp
        ) > timestampTolerance) {

        return false;
    }

    // ==========================================
    // Validate point-cloud metadata
    // ==========================================

    if (measurement.points.size() !=
            measurement.validPoints ||

        measurement.validPoints >
            measurement.totalRays ||

        measurement.ranges.size() !=
            measurement.totalRays) {

        return false;
    }

    // ==========================================
    // Validate translation
    // ==========================================

    for (const double value : pose.position) {

        if (!std::isfinite(value)) {
            return false;
        }
    }

    // ==========================================
    // Validate rotation matrix elements
    // ==========================================

    for (const double value : pose.rotation) {

        if (!std::isfinite(value)) {
            return false;
        }
    }

    // ==========================================
    // Ensure sufficient rendering capacity
    // ==========================================

    if (renderPoints_.capacity() <
        measurement.points.size()) {

        renderPoints_.reserve(
            measurement.points.size()
        );
    }

    // ==========================================
    // Transform valid points into world frame
    // ==========================================

    for (const auto& point : measurement.points) {

        if (!std::isfinite(point.x) ||
            !std::isfinite(point.y) ||
            !std::isfinite(point.z) ||
            !std::isfinite(point.range)) {

            continue;
        }

        if (point.range < minRange_ ||
            point.range > maxRange_) {

            continue;
        }

        LiDARRenderPoint renderPoint =
            transformPoint(point, pose);

        if (!std::isfinite(renderPoint.x) ||
            !std::isfinite(renderPoint.y) ||
            !std::isfinite(renderPoint.z)) {

            continue;
        }

        renderPoints_.push_back(renderPoint);
    }

    // ==========================================
    // Update scan metadata
    // ==========================================

    sequence_ = measurement.sequence;

    timestamp_ = measurement.timestamp;

    return true;
}