#pragma once

#include "SensorTypes.h"
#include "LiDARConfig.h"

#include <array>
#include <vector>
#include <cstddef>
#include <cstdint>

class LiDARPerception;

enum class LiDARColorMode {
    Range,
    Height
};

struct LiDARRenderPoint {

    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;

    std::array<float, 4> color{
        1.0f, 1.0f, 1.0f, 1.0f
    };
};


struct LiDARBoundingBox {

    std::uint32_t clusterId = 0;

    std::array<LiDARRenderPoint, 8> corners;

    std::size_t pointCount = 0;

    float distance = 0.0f;
};


class LiDARVisualizer {

public:

    LiDARVisualizer() = default;

    bool initialize(
        const LiDARConfig& config
    );

    void reset();

    bool update(
        const LiDARData& measurement,
        const LiDARScanPose& pose
    );

    // Display processed PCL clusters.
    bool updateClusters(
        const LiDARData& measurement,
        const LiDARScanPose& pose,
        const LiDARPerception& perception
    );

    void setEnabled(bool enabled);

    bool isEnabled() const;

    void setPointSize(float size);

    float pointSize() const;

    void setColorMode(
        LiDARColorMode mode
    );

    LiDARColorMode colorMode() const;

    const std::vector<LiDARRenderPoint>&
    renderPoints() const;

    // Optional diagnostic: valid sensor returns before perception filtering.
    const std::vector<LiDARRenderPoint>& diagnosticSensorPoints() const {
        return diagnosticSensorPoints_;
    }

    const std::vector<LiDARBoundingBox>&
        boundingBoxes() const;

    std::size_t boundingBoxCount() const;

    const std::vector<
        std::array<LiDARRenderPoint, 8>>&
        egoVehicleGeometry() const;

    const std::vector<LiDARRenderPoint>&
        groundSurfaceVertices() const;

    const std::vector<std::uint32_t>&
        groundSurfaceIndices() const;


    std::size_t pointCount() const;

    std::uint64_t sequence() const;

    double timestamp() const;

private:

    bool initialized_ = false;

    bool enabled_ = true;

    float pointSize_ = 2.0f;

    LiDARColorMode colorMode_ =
        LiDARColorMode::Range;

    float minRange_ = 0.5f;

    float maxRange_ = 200.0f;

    float minHeight_ = -2.0f;

    float maxHeight_ = 10.0f;

    std::uint64_t sequence_ = 0;

    double timestamp_ = 0.0;

    std::vector<LiDARRenderPoint>
        renderPoints_;

    std::vector<LiDARRenderPoint> diagnosticSensorPoints_;

    std::vector<LiDARBoundingBox>
        boundingBoxes_;

    std::vector<
        std::array<LiDARRenderPoint, 8>>
        egoVehicleGeometry_;

    std::vector<LiDARRenderPoint>
        groundSurfaceVertices_;

    std::vector<std::uint32_t>
        groundSurfaceIndices_;


    static constexpr std::size_t
        kMaxBoundingBoxes = 256;


    LiDARRenderPoint transformPoint(
        const LiDARPoint& point,
        const LiDARScanPose& pose
    ) const;

    std::array<float, 4> rangeColor(
        float range
    ) const;

    std::array<float, 4> heightColor(
        float height
    ) const;

    static std::array<float, 4>
    colorMap(float normalizedValue);
};