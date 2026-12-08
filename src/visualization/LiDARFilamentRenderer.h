#pragma once

#include "LiDARVisualizer.h"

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
        const LiDARVisualizer& visualizer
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

private:

    // Borrowed MuJoCo rendering resources.

    mjrfContext* context_ = nullptr;

    mjrfScene* scene_ = nullptr;

    // Owned GPU resources.

    mjrfMesh* mesh_ = nullptr;

    mjrfRenderable* renderable_ = nullptr;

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