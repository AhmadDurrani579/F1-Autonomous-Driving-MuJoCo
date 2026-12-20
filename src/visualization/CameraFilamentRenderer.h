#pragma once

#include "../sensors/CameraSensor.h"

#include "render/filament/support/renderer.h"

#include <cstdint>
#include <string>
#include <vector>

namespace mujoco::studio {

class CameraFilamentRenderer {

public:

    CameraFilamentRenderer() = default;

    ~CameraFilamentRenderer() = default;

    CameraFilamentRenderer(
        const CameraFilamentRenderer&
    ) = delete;

    CameraFilamentRenderer& operator=(
        const CameraFilamentRenderer&
    ) = delete;

    // Initialize the independent GPU render target.

    bool initialize(
        Renderer& renderer,
        const CameraConfig& config,
        std::string& error
    );

    // Detach from the Studio renderer.

    void reset() noexcept;

    // Render a camera image and retrieve RGB pixels.

    bool capture(
        const mjModel* model,
        mjData* data,
        const CameraCaptureRequest& request,
        const Renderer::View& sceneView,
        std::vector<std::uint8_t>& pixels,
        double& acquisitionTimeMs,
        std::string& error
    );

    // Renderer status

    bool isInitialized() const noexcept;

    int width() const noexcept;

    int height() const noexcept;

    std::uint64_t frameCount() const noexcept;

private:

    // Non-owning pointer to the existing Studio renderer.

    Renderer* renderer_ = nullptr;

    // Independent camera render target.

    Renderer::RenderTargetHandle renderTarget_ =
        Renderer::kInvalidRenderTarget;

    static constexpr const char* kTargetName =
        "f1_front_rgb";

    // Render target properties.

    int width_ = 0;

    int height_ = 0;

    bool initialized_ = false;

    std::uint64_t frameCount_ = 0;
};

}  // namespace mujoco::studio