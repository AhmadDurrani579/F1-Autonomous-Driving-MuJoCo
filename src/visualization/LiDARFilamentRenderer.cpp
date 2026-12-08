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
    // Remove the scene reference before
    // destroying any GPU resources.

    detachFromScene();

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
    const LiDARVisualizer& visualizer)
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

        // Prevent reattaching stale points.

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

    const std::size_t count =
        points.size();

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
        count == pointCount_) {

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

    std::copy(
        points.begin(),
        points.end(),
        uploadBuffer->vertices.begin()
    );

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
    enabled_ = enabled;

    if (!enabled_) {

        detachFromScene();

        // Require a fresh upload when rendering
        // is enabled again.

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

