#include <cstdint>
#include <cstring>
#include <cstdlib>
#include "LiDARVisualizer.h"
#include "../perception/LiDARPerception.h"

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
    boundingBoxes_.clear();
    egoVehicleGeometry_.clear();
    groundSurfaceVertices_.clear();
    groundSurfaceIndices_.clear();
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
    boundingBoxes_.clear();
    egoVehicleGeometry_.clear();
    groundSurfaceVertices_.clear();
    groundSurfaceIndices_.clear();

    // ==========================================
    // Validate initialization
    // ==========================================

    if (!initialized_) {
        return false;
    }

    // Remove previous scan while retaining
    // allocated vector capacity.

    renderPoints_.clear();
    boundingBoxes_.clear();
    egoVehicleGeometry_.clear();
    groundSurfaceVertices_.clear();
    groundSurfaceIndices_.clear();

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

// ==============================================
// F1_CLUSTER_VISUALIZATION
// ==============================================

bool LiDARVisualizer::updateClusters(
    const LiDARData& measurement,
    const LiDARScanPose& pose,
    const LiDARPerception& perception)
{
    // Reuse existing validation and scan metadata.
    if (!update(measurement, pose)) {
        return false;
    }

    const auto& stats = perception.statistics();

    // Never display stale perception results.
    if (!stats.valid ||
        stats.sequence != measurement.sequence ||
        std::abs(stats.timestamp -
                 measurement.timestamp) > 1e-9) {

        renderPoints_.clear();
        boundingBoxes_.clear();
        egoVehicleGeometry_.clear();
        groundSurfaceVertices_.clear();
        groundSurfaceIndices_.clear();
        return false;
    }

    // Copy only for opt-in diagnostics. These are valid, range-checked
    // sensor returns; they are not the unfiltered ray buffer.
    const char* pointDiag = std::getenv("F1_POINT_DIAG");
    diagnosticSensorPoints_.clear();
    if (pointDiag && std::strcmp(pointDiag, "1") == 0 &&
        renderPoints_.size() <= 65536) {
        diagnosticSensorPoints_ = renderPoints_;
    }
    // Replace raw rendering points with processed
    // perception points. Raw sensor data is unchanged.
    renderPoints_.clear();
    boundingBoxes_.clear();
    egoVehicleGeometry_.clear();
    groundSurfaceVertices_.clear();
    groundSurfaceIndices_.clear();

    const auto& ground =
        perception.getGroundCloud();

    const auto& nonGround =
        perception.getNonGroundCloud();

    const auto& clusters =
        perception.getClusters();

    // Distinct diagnostic cluster colours.
    static constexpr float palette[][3] = {
        {0.15f, 1.00f, 0.25f},
        {0.10f, 0.75f, 1.00f},
        {1.00f, 0.35f, 0.10f},
        {0.85f, 0.30f, 1.00f},
        {1.00f, 0.90f, 0.10f},
        {1.00f, 0.20f, 0.55f},
        {0.10f, 1.00f, 0.85f},
        {0.45f, 0.45f, 1.00f},
        {0.85f, 0.65f, 0.25f},
        {0.55f, 1.00f, 0.10f},
        {1.00f, 0.45f, 0.65f},
        {0.40f, 0.80f, 0.95f}
    };

    constexpr std::size_t paletteSize =
        sizeof(palette) / sizeof(palette[0]);

    using Color = std::array<float, 4>;

    const Color groundColor{
        0.35f, 0.35f, 0.35f, 1.0f
    };

    const Color unclusteredColor{
        0.65f, 0.65f, 0.65f, 1.0f
    };

    const Color invalidColor{
        1.0f, 0.25f, 0.25f, 1.0f
    };

    // Each label corresponds to an index in the
    // filtered non-ground cloud, NOT raw LiDAR.
    std::vector<int> labels(
        nonGround.size(), -1
    );

    if (stats.clusteringValid) {

        for (std::size_t c = 0;
             c < clusters.size(); ++c) {

            for (const int index :
                 clusters[c].indices) {

                if (index >= 0 &&
                    static_cast<std::size_t>(index)
                        < labels.size()) {

                    labels[index] =
                        static_cast<int>(c);
                }
            }
        }
    }

    renderPoints_.reserve(
        ground.size() + nonGround.size()
    );

    // Reuse existing coordinate transformation.
    const auto appendPoint =
        [&](const auto& point,
            const Color& color)
    {
        if (!std::isfinite(point.x) ||
            !std::isfinite(point.y) ||
            !std::isfinite(point.z)) {
            return;
        }

        LiDARPoint localPoint{};

        localPoint.x = point.x;
        localPoint.y = point.y;
        localPoint.z = point.z;

        localPoint.range = std::sqrt(
            point.x * point.x +
            point.y * point.y +
            point.z * point.z
        );

        auto rendered =
            transformPoint(localPoint, pose);

        if (!std::isfinite(rendered.x) ||
            !std::isfinite(rendered.y) ||
            !std::isfinite(rendered.z)) {
            return;
        }

        rendered.color = color;

        renderPoints_.push_back(rendered);
    };

    // Ground points are displayed in grey.
    for (const auto& point : ground.points) {

        appendPoint(point, groundColor);
    }

    // Assign one colour to each detected cluster.
    for (std::size_t i = 0;
         i < nonGround.size(); ++i) {

        Color color = unclusteredColor;

        if (!stats.clusteringValid) {

            color = invalidColor;

        } else if (labels[i] >= 0) {

            const auto& cluster =
                clusters[labels[i]];

            const std::size_t paletteIndex =
                cluster.id % paletteSize;

            color = {
                palette[paletteIndex][0],
                palette[paletteIndex][1],
                palette[paletteIndex][2],
                1.0f
            };
        }

        appendPoint(nonGround.points[i], color);
    }


    // ==========================================

    // F1_GROUND_SURFACE_WORLD_MESH

    const auto& surface =
        perception.getGroundSurface();

    if (surface.statistics.valid &&
        !surface.vertices.empty() &&
        !surface.indices.empty() &&
        surface.indices.size() % 3 == 0) {

        groundSurfaceVertices_.reserve(
            surface.vertices.size()
        );

        bool validMesh = true;

        for (const auto& vertex : surface.vertices) {

            LiDARPoint local{};

            local.x = vertex.x;
            local.y = vertex.y;

            // Small visual offset below the points
            // to reduce overlapping geometry.
            local.z = vertex.z - 0.02f;

            local.range = std::sqrt(
                local.x * local.x +
                local.y * local.y +
                local.z * local.z
            );

            auto world = transformPoint(
                local,
                pose
            );

            if (!std::isfinite(world.x) ||
                !std::isfinite(world.y) ||
                !std::isfinite(world.z)) {

                validMesh = false;
                break;
            }

            const float confidence =
                std::clamp(
                    vertex.confidence,
                    0.0f,
                    1.0f
                );

            // Dark grey surface, lighter where
            // directly supported by measurements.

            world.color = {
                0.13f + confidence * 0.12f,
                0.17f + confidence * 0.12f,
                0.21f + confidence * 0.12f,
                1.0f
            };

            groundSurfaceVertices_.push_back(
                world
            );
        }

        if (validMesh) {

            for (const auto index : surface.indices) {

                if (index >=
                    groundSurfaceVertices_.size()) {

                    validMesh = false;
                    break;
                }
            }
        }

        if (validMesh) {

            groundSurfaceIndices_ =
                surface.indices;

        } else {

            groundSurfaceVertices_.clear();
            groundSurfaceIndices_.clear();
        }
    }

    // F1_ROAD_CORRIDOR_WORLD_MESH
    //
    // Append inferred corridor geometry to the
    // existing measured ground surface.
    //
    // Keep the corridor slightly below measured
    // ground to reduce overlapping surfaces.

    const char* corridorEnabled =
        std::getenv("F1_LIDAR_ROAD_CORRIDOR");

    if (corridorEnabled &&
        std::strcmp(corridorEnabled, "1") == 0) {

        const auto& corridor =
            perception.getRoadCorridor();

        const auto& corridorMesh =
            perception.getSelectedCorridorMesh();

        if (perception.getSelectedCorridorMesh().statistics.valid &&
            !corridorMesh.vertices.empty() &&
            !corridorMesh.indices.empty() &&
            corridorMesh.indices.size() % 3 == 0) {

            const std::size_t originalVertices =
                groundSurfaceVertices_.size();

            const std::size_t originalIndices =
                groundSurfaceIndices_.size();

            bool validCorridor =
                originalVertices +
                    corridorMesh.vertices.size()
                        <= 12870 &&

                originalIndices +
                    corridorMesh.indices.size()
                        <= 75570;

            // Validate all source indices first.

            for (const auto index :
                 corridorMesh.indices) {

                if (index >=
                    corridorMesh.vertices.size()) {

                    validCorridor = false;
                    break;
                }
            }

            if (validCorridor) {

                groundSurfaceVertices_.reserve(
                    originalVertices +
                    corridorMesh.vertices.size()
                );

                for (const auto& vertex :
                     corridorMesh.vertices) {

                    LiDARPoint local{};

                    local.x = vertex.x;
                    local.y = vertex.y;

                    // Ground mesh offset is -0.02 m.
                    // Corridor stays underneath it.

                    local.z = vertex.z - 0.06f;

                    local.range = std::sqrt(
                        local.x * local.x +
                        local.y * local.y +
                        local.z * local.z
                    );

                    auto world = transformPoint(
                        local,
                        pose
                    );

                    if (!std::isfinite(world.x) ||
                        !std::isfinite(world.y) ||
                        !std::isfinite(world.z)) {

                        validCorridor = false;
                        break;
                    }

                    const float confidence =
                        std::clamp(
                            vertex.confidence,
                            0.0f,
                            1.0f
                        );

                    // Muted green for inferred
                    // corridor, not measured ground.

                    world.color = {
                        0.05f + confidence * 0.04f,
                        0.16f + confidence * 0.18f,
                        0.10f + confidence * 0.08f,
                        1.0f
                    };

                    groundSurfaceVertices_
                        .push_back(world);
                }
            }

            if (validCorridor) {

                groundSurfaceIndices_.reserve(
                    originalIndices +
                    corridorMesh.indices.size()
                );

                const auto offset =
                    static_cast<std::uint32_t>(
                        originalVertices
                    );

                for (const auto index :
                     corridorMesh.indices) {

                    groundSurfaceIndices_
                        .push_back(offset + index);
                }

            } else {

                // Preserve the measured ground if
                // corridor geometry is invalid.

                groundSurfaceVertices_.resize(
                    originalVertices
                );

                groundSurfaceIndices_.resize(
                    originalIndices
                );
            }
        }
    }

    // F1_EGO_VEHICLE_GEOMETRY
    //
    // Chassis coordinates:
    // +X forward, +Y left, +Z upward.
    //
    // LiDAR mounting: (0.5, 0.0, 0.8).

    egoVehicleGeometry_.reserve(8);

    auto addEgoComponent = [&](
        float x0, float x1,
        float y0, float y1,
        float z0, float z1,
        const std::array<float, 4>& color)
    {
        const float coordinates[8][3] = {

            {x0, y0, z0},
            {x1, y0, z0},
            {x1, y1, z0},
            {x0, y1, z0},

            {x0, y0, z1},
            {x1, y0, z1},
            {x1, y1, z1},
            {x0, y1, z1}
        };

        std::array<LiDARRenderPoint, 8> corners{};

        for (std::size_t i = 0; i < 8; ++i) {

            LiDARPoint point{};

            // Chassis frame -> LiDAR frame.

            point.x = coordinates[i][0] - 0.5f;
            point.y = coordinates[i][1];
            point.z = coordinates[i][2] - 0.8f;

            point.range = std::sqrt(
                point.x * point.x +
                point.y * point.y +
                point.z * point.z
            );

            // Captured LiDAR frame -> world.

            auto world = transformPoint(
                point,
                pose
            );

            if (!std::isfinite(world.x) ||
                !std::isfinite(world.y) ||
                !std::isfinite(world.z)) {
                return;
            }

            world.color = color;

            corners[i] = world;
        }

        egoVehicleGeometry_.push_back(corners);
    };

    const std::array<float, 4> bodyColor = {
        0.80f, 0.88f, 1.0f, 1.0f
    };

    const std::array<float, 4> wingColor = {
        0.25f, 0.65f, 1.0f, 1.0f
    };

    const std::array<float, 4> wheelColor = {
        0.50f, 0.55f, 0.60f, 1.0f
    };

    // Main chassis.
    addEgoComponent(
        -1.75f, 0.95f,
        -0.48f, 0.48f,
        0.16f, 0.78f,
        bodyColor
    );

    // Front nose.
    addEgoComponent(
        0.95f, 2.30f,
        -0.20f, 0.20f,
        0.20f, 0.47f,
        bodyColor
    );

    // Front wing.
    addEgoComponent(
        2.25f, 2.65f,
        -0.98f, 0.98f,
        0.10f, 0.23f,
        wingColor
    );

    // Rear wing.
    addEgoComponent(
        -2.55f, -2.10f,
        -0.85f, 0.85f,
        0.85f, 1.05f,
        wingColor
    );

    // Front wheels.
    for (float y : {-0.83f, 0.83f}) {

        addEgoComponent(
            1.80f - 0.36f,
            1.80f + 0.36f,
            y - 0.15f,
            y + 0.15f,
            0.0f, 0.72f,
            wheelColor
        );
    }

    // Rear wheels.
    for (float y : {-0.80f, 0.80f}) {

        addEgoComponent(
            -1.80f - 0.36f,
            -1.80f + 0.36f,
            y - 0.20f,
            y + 0.20f,
            0.0f, 0.72f,
            wheelColor
        );
    }

    // F1_BOUNDING_BOX_GEOMETRY
    // ==========================================

    if (stats.clusteringValid) {

        boundingBoxes_.reserve(
            kMaxBoundingBoxes
        );

        // Prioritize nearest clusters if capacity
        // is exceeded. Original IDs are unchanged.

        std::vector<const ObstacleCluster*> ordered;

        ordered.reserve(clusters.size());

        for (const auto& cluster : clusters) {

            if (!cluster.minPoint.allFinite() ||
                !cluster.maxPoint.allFinite() ||
                !std::isfinite(cluster.distance)) {

                continue;
            }

            ordered.push_back(&cluster);
        }

        const std::size_t count =
            std::min(
                ordered.size(),
                kMaxBoundingBoxes
            );

        std::partial_sort(
            ordered.begin(),
            ordered.begin() + count,
            ordered.end(),

            [](const ObstacleCluster* a,
               const ObstacleCluster* b) {

                return a->distance < b->distance;
            }
        );

        for (std::size_t i = 0;
             i < count; ++i) {

            const auto& cluster = *ordered[i];

            const auto& lo = cluster.minPoint;
            const auto& hi = cluster.maxPoint;

            if ((hi.array() < lo.array()).any()) {
                continue;
            }

            LiDARBoundingBox box;

            box.clusterId = cluster.id;
            box.pointCount = cluster.pointCount;
            box.distance = cluster.distance;

            const std::size_t paletteIndex =
                cluster.id % paletteSize;

            const Color color = {
                palette[paletteIndex][0],
                palette[paletteIndex][1],
                palette[paletteIndex][2],
                1.0f
            };

            // Corner ordering:
            // 0-3: bottom rectangle
            // 4-7: top rectangle

            const float coordinates[8][3] = {

                {lo.x(), lo.y(), lo.z()},
                {hi.x(), lo.y(), lo.z()},
                {hi.x(), hi.y(), lo.z()},
                {lo.x(), hi.y(), lo.z()},

                {lo.x(), lo.y(), hi.z()},
                {hi.x(), lo.y(), hi.z()},
                {hi.x(), hi.y(), hi.z()},
                {lo.x(), hi.y(), hi.z()}
            };

            bool validBox = true;

            for (std::size_t corner = 0;
                 corner < 8; ++corner) {

                LiDARPoint localPoint{};

                localPoint.x =
                    coordinates[corner][0];

                localPoint.y =
                    coordinates[corner][1];

                localPoint.z =
                    coordinates[corner][2];

                localPoint.range = std::sqrt(
                    localPoint.x * localPoint.x +
                    localPoint.y * localPoint.y +
                    localPoint.z * localPoint.z
                );

                auto worldPoint =
                    transformPoint(
                        localPoint,
                        pose
                    );

                if (!std::isfinite(worldPoint.x) ||
                    !std::isfinite(worldPoint.y) ||
                    !std::isfinite(worldPoint.z)) {

                    validBox = false;
                    break;
                }

                worldPoint.color = color;

                box.corners[corner] = worldPoint;
            }

            if (validBox) {

                boundingBoxes_.push_back(box);
            }
        }
    }

    return true;
}


const std::vector<LiDARBoundingBox>&
LiDARVisualizer::boundingBoxes() const
{
    return boundingBoxes_;
}

std::size_t
LiDARVisualizer::boundingBoxCount() const
{
    return boundingBoxes_.size();
}


const std::vector<
    std::array<LiDARRenderPoint, 8>>&
LiDARVisualizer::egoVehicleGeometry() const
{
    return egoVehicleGeometry_;
}


const std::vector<LiDARRenderPoint>&
LiDARVisualizer::groundSurfaceVertices() const
{
    return groundSurfaceVertices_;
}

const std::vector<std::uint32_t>&
LiDARVisualizer::groundSurfaceIndices() const
{
    return groundSurfaceIndices_;
}
