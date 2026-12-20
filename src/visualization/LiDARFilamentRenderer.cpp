#include <array>
#include <cstring>
#include <cstdlib>
#include <cstdio>
#include <utility>
#include "LiDARFilamentRenderer.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <type_traits>

// ==============================================
// Validate vertex memory layout
// ==============================================

static_assert(
    std::is_standard_layout<LiDARRenderPoint>::value,
    "LiDAR vertex must use standard memory layout"
);

static_assert(
    sizeof(LiDARRenderPoint) == 7 * sizeof(float),
    "Unexpected LiDAR vertex size"
);

static_assert(
    offsetof(LiDARRenderPoint, color) ==
        3 * sizeof(float),
    "Unexpected LiDAR colour offset"
);

// ==============================================
// Asynchronous GPU upload memory
// ==============================================

namespace {

// Owns CPU vertex memory until Filament has
// finished consuming the uploaded data.

struct LiDARUploadBuffer {

    std::vector<LiDARRenderPoint> vertices;
};

// Called automatically by MuJoCo when the
// uploaded CPU memory is no longer required.

void releaseLiDARUploadBuffer(void* userData)
{
    auto* buffer =
        static_cast<LiDARUploadBuffer*>(userData);

    delete buffer;
}


struct BoundingBoxUploadBuffer {

    std::vector<LiDARRenderPoint> vertices;

    std::vector<std::uint32_t> indices;
};

void releaseBoundingBoxUploadBuffer(void* userData)
{
    delete static_cast<
        BoundingBoxUploadBuffer*>(userData);
}

} // namespace

// ==============================================
// Destructor
// ==============================================

LiDARFilamentRenderer::~LiDARFilamentRenderer()
{
    reset();
}

// ==============================================
// Initialize GPU resources
// ==============================================

bool LiDARFilamentRenderer::initialize(
    mjrfContext* context,
    mjrfScene* scene,
    std::size_t maxPoints)
{
    reset();

    // Validate borrowed rendering resources.

    if (!context ||
        !scene ||
        maxPoints == 0 ||
        maxPoints >
            static_cast<std::size_t>(
                std::numeric_limits<int>::max() /
                sizeof(std::uint32_t)
            )) {

        return false;
    }

    context_ = context;

    scene_ = scene;

    capacity_ = maxPoints;

    try {

        // Create reusable GPU mesh.

        if (!createMesh()) {

            reset();

            return false;
        }

        // Create rendering object.

        if (!createRenderable()) {

            reset();

            return false;
        }

        initialized_ = true;

        return true;

    } catch (...) {

        reset();

        return false;
    }
}

// ==============================================
// Create GPU mesh
// ==============================================

bool LiDARFilamentRenderer::createMesh()
{
    if (!context_ || capacity_ == 0) {

        return false;
    }

    mjrfMeshConfig config;

    mjrf_defaultMeshConfig(&config);

    // Fixed GPU buffer capacity.

    config.max_vertices = capacity_;

    config.max_indices = capacity_;

    config.num_attributes = 2;

    // ==========================================
    // Vertex position: X, Y, Z
    // ==========================================

    config.attributes[0].usage =
        mjVERTEX_ATTRIBUTE_USAGE_POSITION;

    config.attributes[0].type =
        mjVERTEX_ATTRIBUTE_TYPE_FLOAT3;

    // ==========================================
    // Vertex colour: R, G, B, A
    // ==========================================

    config.attributes[1].usage =
        mjVERTEX_ATTRIBUTE_USAGE_COLOR;

    config.attributes[1].type =
        mjVERTEX_ATTRIBUTE_TYPE_FLOAT4;

    // ==========================================
    // Interleaved vertex format
    //
    // X Y Z R G B A
    //
    // Seven floats = 28 bytes per vertex.
    // ==========================================

    config.interleaved = true;

    config.index_type =
        mjINDEX_TYPE_U32;

    // Custom native Filament POINTS extension.

    config.primitive_type =
        mjMESH_PRIMITIVE_TYPE_POINTS;

    mesh_ = mjrf_createMesh(
        context_,
        &config
    );

    return mesh_ != nullptr;
}

// ==============================================
// Create renderable
// ==============================================

bool LiDARFilamentRenderer::createRenderable()
{
    if (!context_ || !mesh_) {

        return false;
    }

    mjrfRenderableParams params;

    mjrf_defaultRenderableParams(&params);

    // LiDAR points do not require shadows.

    params.cast_shadow = false;

    params.receive_shadow = false;

    renderable_ = mjrf_createRenderable(
        context_,
        &params
    );

    if (!renderable_) {

        return false;
    }

    // ==========================================
    // Configure material
    //
    // MaterialManager automatically selects
    // kUnlitLidar for POINTS meshes containing
    // vertex colour attributes.
    // ==========================================

    mjrfMaterial material;

    mjrf_defaultMaterial(&material);

    material.color[0] = 1.0f;
    material.color[1] = 1.0f;
    material.color[2] = 1.0f;
    material.color[3] = 1.0f;

    material.decor = false;

    material.point_size = pointSize_;

    mjrf_setRenderableMaterial(
        renderable_,
        &material
    );

    // ==========================================
    // Identity world transformation
    //
    // LiDARVisualizer has already transformed
    // points from the sensor frame into the
    // world coordinate frame.
    // ==========================================

    const float position[3] = {

        0.0f,
        0.0f,
        0.0f
    };

    const float rotation[9] = {

        1.0f, 0.0f, 0.0f,

        0.0f, 1.0f, 0.0f,

        0.0f, 0.0f, 1.0f
    };

    const float size[3] = {

        1.0f,
        1.0f,
        1.0f
    };

    mjrf_setRenderablePose(
        renderable_,
        position,
        rotation
    );

    mjrf_setRenderableSize(
        renderable_,
        size
    );

    return true;
}

// ==============================================
// Attach renderable to scene
// ==============================================

void LiDARFilamentRenderer::attachToScene()
{
    if (!initialized_ ||
        !enabled_ ||
        !scene_ ||
        !renderable_ ||
        attachedToScene_ ||
        pointCount_ == 0) {

        return;
    }

    mjrf_addSceneRenderable(
        scene_,
        renderable_
    );

    attachedToScene_ = true;
}

// ==============================================
// Detach renderable from scene
// ==============================================

void LiDARFilamentRenderer::detachFromScene()
{
    hideMPCPrediction();


    liveEgoRequested_ = false;
    hideLiveEgo();


    if (!attachedToScene_ ||
        !scene_ ||
        !renderable_) {

        return;
    }

    mjrf_removeSceneRenderable(
        scene_,
        renderable_
    );

    attachedToScene_ = false;
}

// ==============================================
// Release GPU resources
// ==============================================

void LiDARFilamentRenderer::reset()
{
    destroyMPCPredictionResources();


    destroyLiveEgoResources();
    destroyBoundingBoxResources();
    destroyGroundSurfaceResources();

    // Remove the scene reference before
    // destroying any GPU resources.

    detachFromScene();
    detachBoundingBoxes();

    // Destroy renderable before its mesh.

    if (renderable_) {

        mjrf_destroyRenderable(renderable_);

        renderable_ = nullptr;
    }

    // Destroy GPU vertex and index buffers.

    if (mesh_) {

        mjrf_destroyMesh(mesh_);

        mesh_ = nullptr;
    }

    // Context and scene are borrowed resources.
    // They remain owned by MuJoCo Studio.

    context_ = nullptr;

    scene_ = nullptr;

    // Reset rendering state.

    initialized_ = false;

    enabled_ = true;

    attachedToScene_ = false;

    indexBufferInitialized_ = false;

    // Reset buffer information.

    capacity_ = 0;

    scanHistory_.clear();
    pointCount_ = 0;

    // Reset scan statistics.

    sequence_ = 0;

    timestamp_ = 0.0;

    uploadTimeMs_ = 0.0;

    pointSize_ = 2.0f;
}

// ==============================================
// Upload a new LiDAR scan to the GPU
// ==============================================

bool LiDARFilamentRenderer::update(
    const LiDARVisualizer& visualizer,
    bool temporal)
{
    // ==========================================
    // Validate renderer state
    // ==========================================

    if (!initialized_ ||
        !context_ ||
        !scene_ ||
        !mesh_ ||
        !renderable_) {

        return false;
    }

    // ==========================================
    // Handle disabled visualization
    // ==========================================

    if (!visualizer.isEnabled()) {

        detachFromScene();
        detachBoundingBoxes();
        detachGroundSurface();

        // Prevent reattaching stale points.

        scanHistory_.clear();
        pointCount_ = 0;

        sequence_ = 0;

        timestamp_ = 0.0;

        uploadTimeMs_ = 0.0;

        return true;
    }

    if (!enabled_) {

        return true;
    }

    // Apply visualization settings before
    // checking for duplicate scans.

    updatePointSize(visualizer.pointSize());


    // ==========================================
    // Retrieve CPU-side point cloud
    // ==========================================

    const auto& points =
        visualizer.renderPoints();

    std::size_t count = points.size();

    const std::uint64_t newSequence =
        visualizer.sequence();

    const double newTimestamp =
        visualizer.timestamp();

    // ==========================================
    // Reject invalid scan metadata
    // ==========================================

    if (newSequence == 0 ||
        !std::isfinite(newTimestamp)) {

        detachFromScene();
        detachBoundingBoxes();
        detachGroundSurface();

        scanHistory_.clear();
        pointCount_ = 0;

        sequence_ = 0;

        timestamp_ = 0.0;

        uploadTimeMs_ = 0.0;

        return false;
    }

    // ==========================================
    // Handle a valid but empty point cloud
    // ==========================================

    if (count == 0) {

        detachFromScene();
        detachBoundingBoxes();
        detachGroundSurface();

        scanHistory_.clear();
        pointCount_ = 0;

        sequence_ = newSequence;

        timestamp_ = newTimestamp;

        uploadTimeMs_ = 0.0;

        return true;
    }

    // ==========================================
    // Validate GPU buffer capacity
    // ==========================================

    if (count > capacity_) {

        detachFromScene();
        detachBoundingBoxes();
        detachGroundSurface();

        scanHistory_.clear();
        pointCount_ = 0;

        sequence_ = 0;

        timestamp_ = 0.0;

        uploadTimeMs_ = 0.0;

        return false;
    }

    // ==========================================
    // Skip duplicate scans
    //
    // Rendering may run at 60 FPS while LiDAR
    // produces only 10 scans per simulation
    // second.
    // ==========================================

    if (newSequence == sequence_ &&
        newTimestamp == timestamp_ &&
        (temporal || count == pointCount_)) {

        attachToScene();

        return true;
    }

    const auto startTime =
        std::chrono::steady_clock::now();

    // ==========================================
    // Allocate independent CPU upload memory
    //
    // Filament can consume memory asynchronously.
    // Therefore, the upload must not directly
    // reference LiDARVisualizer's mutable vector.
    // ==========================================

    std::unique_ptr<LiDARUploadBuffer> uploadBuffer;

    try {

        uploadBuffer =
            std::make_unique<LiDARUploadBuffer>();

        // MuJoCo requires the uploaded vertex
        // count to match the configured capacity.

        uploadBuffer->vertices.resize(capacity_);

    } catch (...) {

        return false;
    }

    // ==========================================
    // Copy valid LiDAR vertices
    // ==========================================

    // Preserve every point in the latest scan.

    std::copy(
        points.begin(),
        points.end(),
        uploadBuffer->vertices.begin()
    );

    if (temporal) {

        // Discard history when simulation time
        // moves backwards or the sensor resets.

        if (newSequence < sequence_ ||
            newTimestamp < timestamp_) {
            scanHistory_.clear();
        }

        // Remove expired world-space measurements.

        while (!scanHistory_.empty() &&
               newTimestamp -
               scanHistory_.front().timestamp >
                   kHistoryMaxAge) {

            scanHistory_.pop_front();
        }

        // Only use unused GPU capacity.
        // Never discard current measurements.

        std::size_t remainingHistory =
            scanHistory_.size();

        for (auto it = scanHistory_.rbegin();
             it != scanHistory_.rend();
             ++it) {

            if (count >= capacity_) {
                break;
            }

            const auto& previous = it->points;

            const std::size_t available =
                capacity_ - count;

            const std::size_t budget =
                std::min(
                    previous.size(),
                    available / remainingHistory
                );

            --remainingHistory;

            if (budget == 0) {
                continue;
            }

            const double age =
                newTimestamp - it->timestamp;

            const float intensity =
                static_cast<float>(
                    std::clamp(
                        1.0 - age / kHistoryMaxAge,
                        0.15,
                        0.75
                    )
                );

            // Uniformly sample historical points
            // across the previous scan.

            for (std::size_t i = 0;
                 i < budget;
                 ++i) {

                const std::size_t index =
                    i * previous.size() / budget;

                auto point = previous[index];

                point.color[0] *= intensity;
                point.color[1] *= intensity;
                point.color[2] *= intensity;

                uploadBuffer->vertices[count++] =
                    point;
            }
        }

        // Retain the unmodified latest scan
        // for subsequent visualization updates.

        try {
            HistoricalScan history;

            history.timestamp = newTimestamp;

            history.points.assign(
                points.begin(),
                points.end()
            );

            scanHistory_.push_back(
                std::move(history)
            );

            while (scanHistory_.size() >
                   kHistoryScans) {

                scanHistory_.pop_front();
            }

        } catch (...) {
            scanHistory_.clear();
        }

    } else {

        // Standard renderer remains single-scan.

        scanHistory_.clear();
    }


    // ==========================================
    // Pad unused vertices
    //
    // Repeat the final valid point so that
    // padding does not introduce unrelated
    // positions into the computed mesh bounds.
    //
    // Only the valid index range is rendered.
    // ==========================================

    std::fill(
        uploadBuffer->vertices.begin() + count,
        uploadBuffer->vertices.end(),
        points.back()
    );

    // ==========================================
    // Configure mesh upload
    // ==========================================

    mjrfMeshData data;

    mjrf_defaultMeshData(&data);

    // Fixed vertex capacity.

    data.num_vertices = capacity_;

    // Interleaved XYZ + RGBA vertex buffer.

    data.vertices[0] =
        uploadBuffer->vertices.data();

    // ==========================================
    // Initialize sequential indices only once
    // ==========================================

    if (!indexBufferInitialized_) {

        data.num_indices = capacity_;

        // MuJoCo automatically generates:
        // 0, 1, 2, 3, ... capacity - 1.

        data.indices = nullptr;

    } else {

        // Zero index count skips index uploads
        // and preserves the existing GPU buffer.

        data.num_indices = 0;

        data.indices = nullptr;
    }

    // ==========================================
    // Calculate world-space mesh bounds
    // ==========================================

    data.compute_bounds = true;

    // ==========================================
    // Transfer upload memory ownership
    //
    // The completion callback will destroy
    // this buffer when it is safe to do so.
    // ==========================================

    data.release =
        &releaseLiDARUploadBuffer;

    data.user_data =
        uploadBuffer.release();

    // ==========================================
    // Submit vertex data to the GPU
    // ==========================================

    mjrf_uploadMesh(
        mesh_,
        &data
    );

    indexBufferInitialized_ = true;

    // ==========================================
    // Update active rendering range
    //
    // Allocated vertices: capacity_
    // Rendered vertices:  count
    //
    // Unused padded vertices are not rendered.
    // ==========================================

    mjrf_setRenderableMesh(
        renderable_,
        mesh_,
        0,
        static_cast<int>(count)
    );

    // ==========================================
    // Store current scan statistics
    // ==========================================

    pointCount_ = count;

    sequence_ = newSequence;

    timestamp_ = newTimestamp;

    // Bounding boxes belong to this same scan.
    // Keep the point cloud operational even if
    // optional bounding box rendering fails.

    if (!uploadGroundSurface(visualizer)) {

        detachGroundSurface();

        std::fprintf(
            stderr,
            "[F1 SOLID GROUND] Upload failed\n"
        );
    }

    if (!uploadBoundingBoxes(visualizer)) {

        detachBoundingBoxes();

        std::fprintf(
            stderr,
            "[F1 BBOX GPU] Upload failed\n"
        );
    }

    if (renderedBoxCount_ > 0 &&
        (newSequence == 1 ||
         newSequence % 20 == 1)) {

        std::printf(
            "[F1 BBOX GPU] scan=%llu "
            "boxes=%zu vertices=%zu lines=%zu\n",
            static_cast<unsigned long long>(
                newSequence
            ),
            renderedBoxCount_,
            renderedBoxCount_ * 8,
            renderedBoxCount_ * 12
        );
    }


    // ==========================================
    // Attach point cloud to the main scene
    // ==========================================

    attachToScene();

    // ==========================================
    // Measure CPU-side upload submission time
    //
    // This does not measure GPU execution or
    // asynchronous upload completion time.
    // ==========================================

    const auto endTime =
        std::chrono::steady_clock::now();

    uploadTimeMs_ =
        std::chrono::duration<double, std::milli>(
            endTime - startTime
        ).count();

    return true;
}

// ==============================================
// Enable or disable rendering
// ==============================================

void LiDARFilamentRenderer::setEnabled(
    bool enabled)
{

    if (!enabled) {

        liveEgoRequested_ = false;
        hideLiveEgo();
    }


    enabled_ = enabled;

    if (!enabled_) {

        detachFromScene();
        detachBoundingBoxes();
        detachGroundSurface();

        // Require a fresh upload when rendering
        // is enabled again.

        scanHistory_.clear();
        pointCount_ = 0;

        sequence_ = 0;

        timestamp_ = 0.0;

        uploadTimeMs_ = 0.0;
    }

    // When enabled again, update() will upload
    // and attach the latest available scan.
}

// ==============================================
// Renderer state
// ==============================================

bool LiDARFilamentRenderer::isEnabled() const
{
    return initialized_ && enabled_;
}

bool LiDARFilamentRenderer::isInitialized() const
{
    return initialized_;
}

// ==============================================
// Rendering statistics
// ==============================================

std::size_t
LiDARFilamentRenderer::pointCount() const
{
    return pointCount_;
}

std::size_t
LiDARFilamentRenderer::capacity() const
{
    return capacity_;
}

std::uint64_t
LiDARFilamentRenderer::sequence() const
{
    return sequence_;
}

double LiDARFilamentRenderer::timestamp() const
{
    return timestamp_;
}

double LiDARFilamentRenderer::uploadTimeMs() const
{
    return uploadTimeMs_;
}

// ==============================================
// Update GPU point size only when it changes
// ==============================================

void LiDARFilamentRenderer::updatePointSize(
    float size)
{
    if (!renderable_ ||
        !std::isfinite(size)) {

        return;
    }

    size = std::clamp(
        size,
        1.0f,
        5.0f
    );

    if (std::abs(size - pointSize_) < 0.001f) {

        return;
    }

    mjrfMaterial material;

    mjrf_defaultMaterial(&material);

    material.color[0] = 1.0f;
    material.color[1] = 1.0f;
    material.color[2] = 1.0f;
    material.color[3] = 1.0f;

    material.decor = false;

    material.point_size = size;

    mjrf_setRenderableMaterial(
        renderable_,
        &material
    );

    pointSize_ = size;
}



// ==============================================
// F1_BOUNDING_BOX_GPU
// ==============================================

bool LiDARFilamentRenderer::createBoundingBoxResources()
{
    if (boundingBoxMesh_ &&
        boundingBoxRenderable_) {

        return true;
    }

    if (!context_ || !scene_) {
        return false;
    }

    destroyBoundingBoxResources();

    mjrfMeshConfig config;

    mjrf_defaultMeshConfig(&config);

    config.max_vertices = kBoxVertexCapacity;
    config.max_indices = kBoxIndexCapacity;

    config.num_attributes = 2;

    config.attributes[0].usage =
        mjVERTEX_ATTRIBUTE_USAGE_POSITION;

    config.attributes[0].type =
        mjVERTEX_ATTRIBUTE_TYPE_FLOAT3;

    config.attributes[1].usage =
        mjVERTEX_ATTRIBUTE_USAGE_COLOR;

    config.attributes[1].type =
        mjVERTEX_ATTRIBUTE_TYPE_FLOAT4;

    config.interleaved = true;

    config.index_type = mjINDEX_TYPE_U32;

    config.primitive_type =
        mjMESH_PRIMITIVE_TYPE_LINES;

    boundingBoxMesh_ =
        mjrf_createMesh(context_, &config);

    if (!boundingBoxMesh_) {
        return false;
    }

    mjrfRenderableParams params;

    mjrf_defaultRenderableParams(&params);

    params.cast_shadow = false;
    params.receive_shadow = false;

    boundingBoxRenderable_ =
        mjrf_createRenderable(
            context_,
            &params
        );

    if (!boundingBoxRenderable_) {

        destroyBoundingBoxResources();

        return false;
    }

    mjrfMaterial material;

    mjrf_defaultMaterial(&material);

    material.color[0] = 1.0f;
    material.color[1] = 1.0f;
    material.color[2] = 1.0f;
    material.color[3] = 1.0f;

    material.decor = false;

    mjrf_setRenderableMaterial(
        boundingBoxRenderable_,
        &material
    );

    const float position[3] = {
        0.0f, 0.0f, 0.0f
    };

    const float rotation[9] = {
        1.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 1.0f
    };

    const float size[3] = {
        1.0f, 1.0f, 1.0f
    };

    mjrf_setRenderablePose(
        boundingBoxRenderable_,
        position,
        rotation
    );

    mjrf_setRenderableSize(
        boundingBoxRenderable_,
        size
    );

    return true;
}

void LiDARFilamentRenderer::detachBoundingBoxes()
{
    if (boundingBoxesAttached_ &&
        scene_ &&
        boundingBoxRenderable_) {

        mjrf_removeSceneRenderable(
            scene_,
            boundingBoxRenderable_
        );
    }

    boundingBoxesAttached_ = false;
    renderedBoxCount_ = 0;
}

void LiDARFilamentRenderer::destroyBoundingBoxResources()
{
    detachBoundingBoxes();

    if (boundingBoxRenderable_) {

        mjrf_destroyRenderable(
            boundingBoxRenderable_
        );

        boundingBoxRenderable_ = nullptr;
    }

    if (boundingBoxMesh_) {

        mjrf_destroyMesh(
            boundingBoxMesh_
        );

        boundingBoxMesh_ = nullptr;
    }

    boundingBoxIndicesInitialized_ = false;
}

// ==============================================
// Upload bounding box corners and line indices
// ==============================================

bool LiDARFilamentRenderer::uploadBoundingBoxes(
    const LiDARVisualizer& visualizer)
{
    const auto& boxes =
        visualizer.boundingBoxes();


    const auto& ego =
        visualizer.egoVehicleGeometry();

    const char* liveEgo =
        std::getenv("F1_LIDAR_LIVE_EGO");

    const bool liveEgoEnabled =
        liveEgo &&
        std::strcmp(liveEgo, "1") == 0;

    liveEgoRequested_ = false;

    if (liveEgoEnabled &&
        enabled_ &&
        visualizer.isEnabled() &&
        !ego.empty()) {

        liveEgoRequested_ =
            uploadLiveEgoGeometry();
    }

    if (!liveEgoRequested_) {

        hideLiveEgo();
    }

    if (!enabled_ ||
        !visualizer.isEnabled() ||
        (boxes.empty() &&
         (ego.empty() || liveEgoRequested_))) {

        detachBoundingBoxes();

        return true;
    }

    const std::size_t obstacleCount =
        std::min(
            boxes.size(),
            kBoxCapacity
        );

    const std::size_t egoCount =
        liveEgoRequested_
            ? 0
            : std::min(
                ego.size(),
                kEgoComponentCapacity
            );

    const std::size_t count =
        obstacleCount + egoCount;

    if (!createBoundingBoxResources()) {

        detachBoundingBoxes();

        return false;
    }

    static constexpr std::uint32_t edges[24] = {

        // Bottom rectangle.
        0, 1, 1, 2,
        2, 3, 3, 0,

        // Top rectangle.
        4, 5, 5, 6,
        6, 7, 7, 4,

        // Vertical edges.
        0, 4, 1, 5,
        2, 6, 3, 7
    };

    std::unique_ptr<BoundingBoxUploadBuffer> buffer;

    try {

        buffer =
            std::make_unique<
                BoundingBoxUploadBuffer>();

        buffer->vertices.resize(
            kBoxVertexCapacity
        );

        for (std::size_t i = 0;
             i < obstacleCount; ++i) {

            std::copy(
                boxes[i].corners.begin(),
                boxes[i].corners.end(),
                buffer->vertices.begin() + i * 8
            );
        }

        for (std::size_t i = 0;
             i < egoCount; ++i) {

            std::copy(
                ego[i].begin(),
                ego[i].end(),
                buffer->vertices.begin() +
                    (obstacleCount + i) * 8
            );
        }

        // Pad unused GPU vertices without
        // expanding the computed scene bounds.

        std::fill(
            buffer->vertices.begin() + count * 8,
            buffer->vertices.end(),
            buffer->vertices[count * 8 - 1]
        );

        // Index topology is constant.

        if (!boundingBoxIndicesInitialized_) {

            buffer->indices.resize(
                kBoxIndexCapacity
            );

            for (std::size_t i = 0;
                 i < kLineBoxCapacity; ++i) {

                const auto base =
                    static_cast<std::uint32_t>(
                        i * 8
                    );

                for (std::size_t j = 0;
                     j < 24; ++j) {

                    buffer->indices[i * 24 + j] =
                        base + edges[j];
                }
            }
        }

    } catch (...) {

        detachBoundingBoxes();

        return false;
    }

    mjrfMeshData data;

    mjrf_defaultMeshData(&data);

    data.num_vertices = kBoxVertexCapacity;

    data.vertices[0] =
        buffer->vertices.data();

    if (!boundingBoxIndicesInitialized_) {

        data.num_indices = kBoxIndexCapacity;

        data.indices = buffer->indices.data();

    } else {

        data.num_indices = 0;

        data.indices = nullptr;
    }

    data.compute_bounds = true;

    // Preserve upload memory until completion.

    data.release =
        &releaseBoundingBoxUploadBuffer;

    data.user_data = buffer.release();

    mjrf_uploadMesh(
        boundingBoxMesh_,
        &data
    );

    boundingBoxIndicesInitialized_ = true;

    // Activate exactly 24 indices per box.

    mjrf_setRenderableMesh(
        boundingBoxRenderable_,
        boundingBoxMesh_,
        0,
        static_cast<int>(count * 24)
    );

    if (!boundingBoxesAttached_) {

        mjrf_addSceneRenderable(
            scene_,
            boundingBoxRenderable_
        );

        boundingBoxesAttached_ = true;
    }

    renderedBoxCount_ = obstacleCount;

    return true;
}


bool LiDARFilamentRenderer::createGroundSurfaceResources()
{
    if (groundSurfaceMesh_ &&
        groundSurfaceRenderable_) {

        return true;
    }

    if (!context_ || !scene_) {
        return false;
    }

    destroyGroundSurfaceResources();

    mjrfMeshConfig config;

    mjrf_defaultMeshConfig(&config);

    config.max_vertices = kGroundVertexCapacity;
    config.max_indices = kGroundIndexCapacity;

    config.num_attributes = 2;

    config.attributes[0].usage =
        mjVERTEX_ATTRIBUTE_USAGE_POSITION;

    config.attributes[0].type =
        mjVERTEX_ATTRIBUTE_TYPE_FLOAT3;

    config.attributes[1].usage =
        mjVERTEX_ATTRIBUTE_USAGE_COLOR;

    config.attributes[1].type =
        mjVERTEX_ATTRIBUTE_TYPE_FLOAT4;

    config.interleaved = true;

    config.index_type = mjINDEX_TYPE_U32;

    config.primitive_type =
        mjMESH_PRIMITIVE_TYPE_TRIANGLES;

    groundSurfaceMesh_ =
        mjrf_createMesh(context_, &config);

    if (!groundSurfaceMesh_) {
        return false;
    }

    mjrfRenderableParams params;

    mjrf_defaultRenderableParams(&params);

    params.cast_shadow = false;
    params.receive_shadow = false;

    groundSurfaceRenderable_ =
        mjrf_createRenderable(
            context_,
            &params
        );

    if (!groundSurfaceRenderable_) {

        destroyGroundSurfaceResources();

        return false;
    }

    mjrfMaterial material;

    mjrf_defaultMaterial(&material);

    material.color[0] = 1.0f;
    material.color[1] = 1.0f;
    material.color[2] = 1.0f;
    material.color[3] = 1.0f;

    material.decor = false;

    // Explicit solid ground material marker.
    material.point_size = 4.9375f;

    mjrf_setRenderableMaterial(
        groundSurfaceRenderable_,
        &material
    );

    const float position[3] = {
        0.0f, 0.0f, 0.0f
    };

    const float rotation[9] = {
        1.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 1.0f
    };

    const float size[3] = {
        1.0f, 1.0f, 1.0f
    };

    mjrf_setRenderablePose(
        groundSurfaceRenderable_,
        position,
        rotation
    );

    mjrf_setRenderableSize(
        groundSurfaceRenderable_,
        size
    );

    return true;
}

void LiDARFilamentRenderer::detachGroundSurface()
{
    if (groundSurfaceAttached_ &&
        scene_ &&
        groundSurfaceRenderable_) {

        mjrf_removeSceneRenderable(
            scene_,
            groundSurfaceRenderable_
        );
    }

    groundSurfaceAttached_ = false;
    renderedGroundTriangleCount_ = 0;
}

void LiDARFilamentRenderer::destroyGroundSurfaceResources()
{
    detachGroundSurface();

    if (groundSurfaceRenderable_) {

        mjrf_destroyRenderable(
            groundSurfaceRenderable_
        );

        groundSurfaceRenderable_ = nullptr;
    }

    if (groundSurfaceMesh_) {

        mjrf_destroyMesh(
            groundSurfaceMesh_
        );

        groundSurfaceMesh_ = nullptr;
    }


}

namespace {

struct SolidGroundUploadBuffer
{
    std::vector<LiDARRenderPoint> vertices;

    std::vector<std::uint32_t> indices;
};

void releaseSolidGroundUploadBuffer(
    void* userData)
{
    delete static_cast<
        SolidGroundUploadBuffer*
    >(userData);
}

} // namespace


bool LiDARFilamentRenderer::uploadGroundSurface(
    const LiDARVisualizer& visualizer)
{
    // Explicit runtime opt-in.

    const char* enabled =
        std::getenv("F1_LIDAR_SOLID_GROUND");

    if (!enabled ||
        std::strcmp(enabled, "1") != 0) {

        detachGroundSurface();

        renderedGroundTriangleCount_ = 0;

        return true;
    }

    const auto& vertices =
        visualizer.groundSurfaceVertices();

    const auto& indices =
        visualizer.groundSurfaceIndices();

    // An unavailable ground estimate is normal.
    // Remove stale geometry without treating
    // it as a renderer failure.

    if (!enabled_ ||
        !visualizer.isEnabled() ||
        vertices.empty() ||
        indices.empty()) {

        detachGroundSurface();

        renderedGroundTriangleCount_ = 0;

        return true;
    }

    // Validate geometry and allocated capacity.

    if (!context_ ||
        !scene_ ||
        vertices.size() > kGroundVertexCapacity ||
        indices.size() > kGroundIndexCapacity ||
        indices.size() % 3 != 0) {

        detachGroundSurface();

        return false;
    }

    for (const auto& vertex : vertices) {

        if (!std::isfinite(vertex.x) ||
            !std::isfinite(vertex.y) ||
            !std::isfinite(vertex.z)) {

            detachGroundSurface();

            return false;
        }
    }

    for (const auto index : indices) {

        if (index >= vertices.size()) {

            detachGroundSurface();

            return false;
        }
    }

    // Persistent allocation, independent
    // from the point cloud and bounding boxes.

    if (!groundSurfaceMesh_ ||
        !groundSurfaceRenderable_) {

        destroyGroundSurfaceResources();

        if (!createGroundSurfaceResources()) {

            destroyGroundSurfaceResources();

            return false;
        }
    }

    using Clock =
        std::chrono::steady_clock;

    const auto start = Clock::now();

    auto buffer =
        std::make_unique<
            SolidGroundUploadBuffer
        >();

    // Preserve the validated fixed-capacity
    // strategy used by our existing renderer.

    buffer->vertices.assign(
        vertices.begin(),
        vertices.end()
    );

    buffer->vertices.resize(
        kGroundVertexCapacity,
        vertices.back()
    );

    buffer->indices.assign(
        indices.begin(),
        indices.end()
    );

    buffer->indices.resize(
        kGroundIndexCapacity,
        0
    );

    mjrfMeshData data;

    mjrf_defaultMeshData(&data);

    data.num_vertices =
        kGroundVertexCapacity;

    data.vertices[0] =
        buffer->vertices.data();

    data.num_indices =
        kGroundIndexCapacity;

    data.indices =
        buffer->indices.data();

    data.compute_bounds = true;

    data.release =
        &releaseSolidGroundUploadBuffer;

    data.user_data =
        buffer.release();

    mjrf_uploadMesh(
        groundSurfaceMesh_,
        &data
    );

    // Render only the reconstructed triangles,
    // not the padded buffer entries.

    mjrf_setRenderableMesh(
        groundSurfaceRenderable_,
        groundSurfaceMesh_,
        0,
        static_cast<int>(indices.size())
    );

    if (!groundSurfaceAttached_) {

        mjrf_addSceneRenderable(
            scene_,
            groundSurfaceRenderable_
        );

        groundSurfaceAttached_ = true;
    }

    renderedGroundTriangleCount_ =
        indices.size() / 3;

    const double uploadMs =
        std::chrono::duration<
            double, std::milli
        >(Clock::now() - start).count();

    const auto seq =
        visualizer.sequence();

    if (seq == 1 || seq % 20 == 1) {

        std::printf(
            "[F1 SOLID GROUND] "
            "scan=%llu vertices=%zu "
            "triangles=%zu upload=%.3fms\n",

            static_cast<unsigned long long>(
                seq
            ),

            vertices.size(),

            renderedGroundTriangleCount_,

            uploadMs
        );
    }

    return true;
}


bool LiDARFilamentRenderer::createLiveEgoResources()
{
    if (liveEgoMesh_ &&
        liveEgoRenderable_) {

        return true;
    }

    if (!context_ || !scene_) {
        return false;
    }

    destroyLiveEgoResources();

    mjrfMeshConfig config;

    mjrf_defaultMeshConfig(&config);

    config.max_vertices = kLiveEgoVertexCapacity;
    config.max_indices = kLiveEgoIndexCapacity;

    config.num_attributes = 2;

    config.attributes[0].usage =
        mjVERTEX_ATTRIBUTE_USAGE_POSITION;

    config.attributes[0].type =
        mjVERTEX_ATTRIBUTE_TYPE_FLOAT3;

    config.attributes[1].usage =
        mjVERTEX_ATTRIBUTE_USAGE_COLOR;

    config.attributes[1].type =
        mjVERTEX_ATTRIBUTE_TYPE_FLOAT4;

    config.interleaved = true;

    config.index_type = mjINDEX_TYPE_U32;

    config.primitive_type =
        mjMESH_PRIMITIVE_TYPE_LINES;

    liveEgoMesh_ =
        mjrf_createMesh(context_, &config);

    if (!liveEgoMesh_) {
        return false;
    }

    mjrfRenderableParams params;

    mjrf_defaultRenderableParams(&params);

    params.cast_shadow = false;
    params.receive_shadow = false;

    liveEgoRenderable_ =
        mjrf_createRenderable(
            context_,
            &params
        );

    if (!liveEgoRenderable_) {

        destroyLiveEgoResources();

        return false;
    }

    mjrfMaterial material;

    mjrf_defaultMaterial(&material);

    material.color[0] = 1.0f;
    material.color[1] = 1.0f;
    material.color[2] = 1.0f;
    material.color[3] = 1.0f;

    material.decor = false;

    mjrf_setRenderableMaterial(
        liveEgoRenderable_,
        &material
    );

    const float position[3] = {
        0.0f, 0.0f, 0.0f
    };

    const float rotation[9] = {
        1.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 1.0f
    };

    const float size[3] = {
        1.0f, 1.0f, 1.0f
    };

    mjrf_setRenderablePose(
        liveEgoRenderable_,
        position,
        rotation
    );

    mjrf_setRenderableSize(
        liveEgoRenderable_,
        size
    );

    return true;
}

bool LiDARFilamentRenderer::uploadLiveEgoGeometry()
{
    if (liveEgoGeometryUploaded_) {

        return true;
    }

    if (!createLiveEgoResources()) {

        return false;
    }

    auto buffer =
        std::make_unique<
            BoundingBoxUploadBuffer>();

    buffer->vertices.reserve(
        kLiveEgoVertexCapacity
    );

    buffer->indices.reserve(
        kLiveEgoIndexCapacity
    );

    static constexpr std::uint32_t edges[24] = {

        0, 1, 1, 2,
        2, 3, 3, 0,

        4, 5, 5, 6,
        6, 7, 7, 4,

        0, 4, 1, 5,
        2, 6, 3, 7
    };

    const auto addEgoComponent = [&](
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

        const auto base =
            static_cast<std::uint32_t>(
                buffer->vertices.size()
            );

        for (const auto& coordinate :
             coordinates) {

            LiDARRenderPoint vertex{};

            // Chassis coordinates -> LiDAR frame.
            //
            // Preserve the original mounting
            // offset used in LiDARVisualizer.

            vertex.x =
                coordinate[0] - 0.5f;

            vertex.y =
                coordinate[1];

            vertex.z =
                coordinate[2] - 0.8f;

            vertex.color = color;

            buffer->vertices.push_back(
                vertex
            );
        }

        for (const auto edge : edges) {

            buffer->indices.push_back(
                base + edge
            );
        }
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

    if (buffer->vertices.size() !=
            kLiveEgoVertexCapacity ||

        buffer->indices.size() !=
            kLiveEgoIndexCapacity) {

        destroyLiveEgoResources();

        return false;
    }

    mjrfMeshData data;

    mjrf_defaultMeshData(&data);

    data.num_vertices =
        kLiveEgoVertexCapacity;

    data.vertices[0] =
        buffer->vertices.data();

    data.num_indices =
        kLiveEgoIndexCapacity;

    data.indices =
        buffer->indices.data();

    data.compute_bounds = true;

    data.release =
        &releaseBoundingBoxUploadBuffer;

    data.user_data =
        buffer.release();

    mjrf_uploadMesh(
        liveEgoMesh_,
        &data
    );

    mjrf_setRenderableMesh(
        liveEgoRenderable_,
        liveEgoMesh_,
        0,
        static_cast<int>(
            kLiveEgoIndexCapacity
        )
    );

    liveEgoGeometryUploaded_ = true;

    std::printf(
        "[F1 LIVE EGO] "
        "Persistent mesh uploaded: "
        "vertices=64 indices=192\n"
    );

    return true;
}


void LiDARFilamentRenderer::hideLiveEgo()
{
    if (liveEgoAttached_ &&
        scene_ &&
        liveEgoRenderable_) {

        mjrf_removeSceneRenderable(
            scene_,
            liveEgoRenderable_
        );
    }

    liveEgoAttached_ = false;
}


void LiDARFilamentRenderer::destroyLiveEgoResources()
{
    hideLiveEgo();

    if (liveEgoRenderable_) {

        mjrf_destroyRenderable(
            liveEgoRenderable_
        );

        liveEgoRenderable_ = nullptr;
    }

    if (liveEgoMesh_) {

        mjrf_destroyMesh(
            liveEgoMesh_
        );

        liveEgoMesh_ = nullptr;
    }

    liveEgoGeometryUploaded_ = false;

    liveEgoRequested_ = false;
}


void LiDARFilamentRenderer::updateEgoPose(
    const mjtNum* position,
    const mjtNum* rotation)
{
    if (!initialized_ ||
        !enabled_ ||
        !liveEgoRequested_ ||
        !liveEgoGeometryUploaded_ ||
        !liveEgoRenderable_ ||
        !scene_ ||
        !position ||
        !rotation) {

        hideLiveEgo();

        return;
    }

    float p[3];
    float r[9];

    for (int i = 0; i < 3; ++i) {

        if (!std::isfinite(position[i])) {

            hideLiveEgo();
            return;
        }

        p[i] =
            static_cast<float>(position[i]);
    }

    for (int i = 0; i < 9; ++i) {

        if (!std::isfinite(rotation[i])) {

            hideLiveEgo();
            return;
        }

        r[i] =
            static_cast<float>(rotation[i]);
    }

    // Transform only the ego vehicle.
    // The environment remains fixed in world
    // coordinates at the captured scan pose.

    mjrf_setRenderablePose(
        liveEgoRenderable_,
        p,
        r
    );

    if (!liveEgoAttached_) {

        mjrf_addSceneRenderable(
            scene_,
            liveEgoRenderable_
        );

        liveEgoAttached_ = true;
    }
}


// F1_MPC_GPU_IMPLEMENTATION

bool LiDARFilamentRenderer::createMPCPredictionResources()
{
    if (mpcPredictionMesh_ &&
        mpcPredictionRenderable_) {

        return true;
    }

    if (!context_ || !scene_) {
        return false;
    }

    destroyMPCPredictionResources();

    mjrfMeshConfig config;

    mjrf_defaultMeshConfig(&config);

    config.max_vertices = MPCPredictionGeometry::kVertexCapacity;
    config.max_indices = MPCPredictionGeometry::kVertexCapacity;

    config.num_attributes = 2;

    config.attributes[0].usage =
        mjVERTEX_ATTRIBUTE_USAGE_POSITION;

    config.attributes[0].type =
        mjVERTEX_ATTRIBUTE_TYPE_FLOAT3;

    config.attributes[1].usage =
        mjVERTEX_ATTRIBUTE_USAGE_COLOR;

    config.attributes[1].type =
        mjVERTEX_ATTRIBUTE_TYPE_FLOAT4;

    config.interleaved = true;

    config.index_type = mjINDEX_TYPE_U32;

    config.primitive_type =
        mjMESH_PRIMITIVE_TYPE_LINES;

    mpcPredictionMesh_ =
        mjrf_createMesh(context_, &config);

    if (!mpcPredictionMesh_) {
        return false;
    }

    mjrfRenderableParams params;

    mjrf_defaultRenderableParams(&params);

    params.cast_shadow = false;
    params.receive_shadow = false;

    mpcPredictionRenderable_ =
        mjrf_createRenderable(
            context_,
            &params
        );

    if (!mpcPredictionRenderable_) {

        destroyMPCPredictionResources();

        return false;
    }

    mjrfMaterial material;

    mjrf_defaultMaterial(&material);

    material.color[0] = 1.0f;
    material.color[1] = 1.0f;
    material.color[2] = 1.0f;
    material.color[3] = 1.0f;

    material.decor = false;

    mjrf_setRenderableMaterial(
        mpcPredictionRenderable_,
        &material
    );

    const float position[3] = {
        0.0f, 0.0f, 0.0f
    };

    const float rotation[9] = {
        1.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 1.0f
    };

    const float size[3] = {
        1.0f, 1.0f, 1.0f
    };

    mjrf_setRenderablePose(
        mpcPredictionRenderable_,
        position,
        rotation
    );

    mjrf_setRenderableSize(
        mpcPredictionRenderable_,
        size
    );

    return true;
}



void LiDARFilamentRenderer::hideMPCPrediction()
{
    if (mpcPredictionAttached_ &&
        scene_ &&
        mpcPredictionRenderable_) {

        mjrf_removeSceneRenderable(

            scene_,

            mpcPredictionRenderable_
        );
    }

    mpcPredictionAttached_ = false;

    mpcPredictionUploaded_ = false;
}


void LiDARFilamentRenderer::destroyMPCPredictionResources()
{
    hideMPCPrediction();

    if (mpcPredictionRenderable_) {

        mjrf_destroyRenderable(
            mpcPredictionRenderable_
        );

        mpcPredictionRenderable_ = nullptr;
    }

    if (mpcPredictionMesh_) {

        mjrf_destroyMesh(
            mpcPredictionMesh_
        );

        mpcPredictionMesh_ = nullptr;
    }

    mpcPredictionSequence_ = 0;

    mpcPredictionTimestamp_ = -1.0;

    mpcPredictionGroundZ_ = 0.0;

    mpcPredictionGeometry_.clear();
}


bool LiDARFilamentRenderer::updateMPCPrediction(

    const MPCPredictionSnapshot& snapshot,

    double simulationTime,

    double groundZ

)
{
    const char* enabled =
        std::getenv("F1_MPC_PREDICTION_VIEW");

    // F1_MPC_FOOTPRINT_GPU
    // Environment setting is fixed for this process.

    static const bool showFootprints = []() {

        const char* value =
            std::getenv("F1_MPC_FOOTPRINT_VIEW");

        return value &&
            std::strcmp(value, "1") == 0;

    }();

    if (!enabled ||

        std::strcmp(enabled, "1") != 0 ||

        !initialized_ ||

        !enabled_ ||

        !context_ ||

        !scene_ ||

        !snapshot.isFresh(simulationTime)) {

        hideMPCPrediction();

        return true;
    }

    // Do not upload the same MPC solution
    // repeatedly at the graphics frame rate.

    if (mpcPredictionUploaded_ &&

        mpcPredictionAttached_ &&

        snapshot.sequence ==
            mpcPredictionSequence_ &&

        snapshot.timestamp ==
            mpcPredictionTimestamp_ &&

        groundZ == mpcPredictionGroundZ_) {

        return true;
    }

    if (!createMPCPredictionResources()) {

        hideMPCPrediction();

        return false;
    }

    const auto geometryStart =
        std::chrono::steady_clock::now();

    if (!mpcPredictionGeometry_.build(

            snapshot,
            simulationTime,
            groundZ,
            showFootprints)) {

        hideMPCPrediction();

        return false;
    }

    const double geometryMs =
        std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now()
                - geometryStart
        ).count();

    constexpr auto capacity =
        MPCPredictionGeometry::kVertexCapacity;

    const auto count =
        mpcPredictionGeometry_.vertexCount;

    if (count == 0 ||

        count > capacity ||

        count % 2 != 0) {

        hideMPCPrediction();

        return false;
    }

    const auto start =
        std::chrono::steady_clock::now();

    std::unique_ptr<LiDARUploadBuffer> buffer;

    try {

        buffer =
            std::make_unique<LiDARUploadBuffer>();

        buffer->vertices.resize(capacity);

        std::copy_n(

            mpcPredictionGeometry_.vertices.begin(),

            count,

            buffer->vertices.begin()
        );

        // Keep padding within valid mesh bounds.

        std::fill(

            buffer->vertices.begin() + count,

            buffer->vertices.end(),

            buffer->vertices[count - 1]
        );

    } catch (...) {

        hideMPCPrediction();

        return false;
    }

    mjrfMeshData data;

    mjrf_defaultMeshData(&data);

    data.num_vertices = capacity;

    data.vertices[0] =
        buffer->vertices.data();

    // Sequential indices form independent
    // pairs of line vertices.

    data.num_indices = capacity;

    data.indices = nullptr;

    data.compute_bounds = true;

    data.release =
        &releaseLiDARUploadBuffer;

    data.user_data =
        buffer.release();

    mjrf_uploadMesh(

        mpcPredictionMesh_,

        &data
    );

    mjrf_setRenderableMesh(

        mpcPredictionRenderable_,

        mpcPredictionMesh_,

        0,

        static_cast<int>(count)
    );

    if (!mpcPredictionAttached_) {

        mjrf_addSceneRenderable(

            scene_,

            mpcPredictionRenderable_
        );

        mpcPredictionAttached_ = true;
    }

    mpcPredictionUploaded_ = true;

    mpcPredictionSequence_ =
        snapshot.sequence;

    mpcPredictionTimestamp_ =
        snapshot.timestamp;

    mpcPredictionGroundZ_ =
        groundZ;

    const double uploadMs =

        std::chrono::duration<
            double,
            std::milli
        >(

            std::chrono::steady_clock::now()
                - start

        ).count();


    if (showFootprints &&
        (snapshot.sequence == 1 ||
         snapshot.sequence % 10 == 1)) {

        std::printf(
            "[F1 MPC FOOTPRINT GPU] "
            "t=%.3f seq=%llu "
            "footprints=%zu "
            "swept_segments=%zu "
            "footprint_lines=%zu "
            "swept_lines=%zu "
            "total_vertices=%zu "
            "capacity=%zu "
            "geometry_ms=%.3f "
            "upload_ms=%.3f "
            "valid=%d\n",

            snapshot.timestamp,

            static_cast<unsigned long long>(
                snapshot.sequence
            ),

            mpcPredictionGeometry_.footprintCount,
            mpcPredictionGeometry_.sweptSegmentCount,
            mpcPredictionGeometry_.footprintLineCount,
            mpcPredictionGeometry_.sweptLineCount,
            mpcPredictionGeometry_.vertexCount,

            MPCPredictionGeometry::kVertexCapacity,

            geometryMs,
            uploadMs,

            static_cast<int>(
                mpcPredictionGeometry_.valid
            )
        );
    }

    if (snapshot.sequence == 1 ||
        snapshot.sequence % 10 == 1) {

        std::printf(

            "[F1 MPC GPU] "

            "t=%.3f seq=%llu "

            "states=%zu lines=%zu "

            "horizon=%.3fs "

            "distance=%.3fm "

            "upload=%.3fms\n",

            snapshot.timestamp,

            static_cast<unsigned long long>(
                snapshot.sequence
            ),

            snapshot.stateCount,

            count / 2,

            snapshot.duration(),

            snapshot.pathLength(),

            uploadMs
        );
    }

    return true;
}
