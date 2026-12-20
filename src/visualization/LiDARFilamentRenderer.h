#include <deque>
#pragma once

#include "LiDARVisualizer.h"
#include "MPCPredictionGeometry.h"

#include <mujoco/mjrender.h>
#include <mujoco/mjrfilament.h>

#include <cstddef>
#include <cstdint>
#include <vector>
class LiDARFilamentRenderer {

public:

    LiDARFilamentRenderer() = default;

    ~LiDARFilamentRenderer();

    // GPU resources must not be copied.

    LiDARFilamentRenderer(
        const LiDARFilamentRenderer&) = delete;

    LiDARFilamentRenderer& operator=(
        const LiDARFilamentRenderer&) = delete;

    // Initialize GPU resources.

    bool initialize(
        mjrfContext* context,
        mjrfScene* scene,
        std::size_t maxPoints
    );

    // Release GPU resources.

    void reset();

    // Upload a new point cloud.

    bool update(
        const LiDARVisualizer& visualizer,
        bool temporal = false
    );

    // Visualization controls.

    void setEnabled(bool enabled);

    bool isEnabled() const;

    bool isInitialized() const;

    // Rendering statistics.

    std::size_t pointCount() const;

    std::size_t capacity() const;

    std::uint64_t sequence() const;

    double timestamp() const;

    double uploadTimeMs() const;

    // F1_LIVE_EGO_GPU

    void updateEgoPose(
        const mjtNum* position,
        const mjtNum* rotation
    );

    void hideLiveEgo();

    // F1_MPC_PREDICTION_GPU

    bool updateMPCPrediction(
        const MPCPredictionSnapshot& snapshot,
        double simulationTime,
        double groundZ = 0.0
    );

    void hideMPCPrediction();


private:

    // F1_TEMPORAL_LIDAR
    struct HistoricalScan {
        double timestamp = 0.0;
        std::vector<LiDARRenderPoint> points;
    };

    std::deque<HistoricalScan> scanHistory_;

    static constexpr std::size_t kHistoryScans = 2;
    static constexpr double kHistoryMaxAge = 0.30;


    // Borrowed MuJoCo rendering resources.

    mjrfContext* context_ = nullptr;

    mjrfScene* scene_ = nullptr;

    // Owned GPU resources.

    mjrfMesh* mesh_ = nullptr;

    mjrfRenderable* renderable_ = nullptr;

    // F1_BOUNDING_BOX_GPU
    static constexpr std::size_t
        kBoxCapacity = 256;

    static constexpr std::size_t
        kEgoComponentCapacity = 8;

    static constexpr std::size_t
        kLineBoxCapacity =
            kBoxCapacity + kEgoComponentCapacity;

    static constexpr std::size_t
        kBoxVertexCapacity = kLineBoxCapacity * 8;

    static constexpr std::size_t
        kBoxIndexCapacity = kLineBoxCapacity * 24;

    mjrfMesh* boundingBoxMesh_ = nullptr;

    mjrfRenderable* boundingBoxRenderable_ = nullptr;

    bool boundingBoxesAttached_ = false;

    bool boundingBoxIndicesInitialized_ = false;

    std::size_t renderedBoxCount_ = 0;

    bool createBoundingBoxResources();

    bool uploadBoundingBoxes(
        const LiDARVisualizer& visualizer
    );

    void detachBoundingBoxes();

    void destroyBoundingBoxResources();

    static constexpr std::size_t
        kLiveEgoVertexCapacity = 64;

    static constexpr std::size_t
        kLiveEgoIndexCapacity = 192;

    mjrfMesh* liveEgoMesh_ = nullptr;

    mjrfRenderable*
        liveEgoRenderable_ = nullptr;

    bool liveEgoAttached_ = false;

    bool liveEgoGeometryUploaded_ = false;

    bool liveEgoRequested_ = false;

    bool createLiveEgoResources();

    bool uploadLiveEgoGeometry();

    void destroyLiveEgoResources();

    // Persistent MPC prediction GPU resources.

    mjrfMesh* mpcPredictionMesh_ = nullptr;

    mjrfRenderable*
        mpcPredictionRenderable_ = nullptr;

    bool mpcPredictionAttached_ = false;

    bool mpcPredictionUploaded_ = false;

    std::uint64_t
        mpcPredictionSequence_ = 0;

    double mpcPredictionTimestamp_ = -1.0;

    double mpcPredictionGroundZ_ = 0.0;

    MPCPredictionGeometry
        mpcPredictionGeometry_;

    bool createMPCPredictionResources();

    void destroyMPCPredictionResources();


    // F1_SOLID_GROUND_GPU

    static constexpr std::size_t
        kGroundVertexCapacity = 12870;

    static constexpr std::size_t
        kGroundIndexCapacity = 75570;

    mjrfMesh* groundSurfaceMesh_ = nullptr;

    mjrfRenderable*
        groundSurfaceRenderable_ = nullptr;

    bool groundSurfaceAttached_ = false;

    std::size_t
        renderedGroundTriangleCount_ = 0;

    bool createGroundSurfaceResources();

    bool uploadGroundSurface(
        const LiDARVisualizer& visualizer
    );

    void detachGroundSurface();

    void destroyGroundSurfaceResources();


    // Rendering state.

    bool initialized_ = false;

    bool enabled_ = true;

    bool attachedToScene_ = false;

    // GPU buffer capacity.

    std::size_t capacity_ = 0;

    std::size_t pointCount_ = 0;

    // Scan metadata.

    std::uint64_t sequence_ = 0;

    double timestamp_ = 0.0;

    double uploadTimeMs_ = 0.0;

    // Current GPU point diameter.
    float pointSize_ = 2.0f;

    // Sequential point indices.

    // Tracks whether the sequential GPU index
// buffer has already been initialized.

    bool indexBufferInitialized_ = false;
    // Internal GPU resource management.

    bool createMesh();

    bool createRenderable();

    void updatePointSize(float size);

    void attachToScene();

    void detachFromScene();
};