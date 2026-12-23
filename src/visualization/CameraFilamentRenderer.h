#pragma once

#include "../sensors/CameraSensor.h"
#include "../sensors/CameraReadbackPool.h"

#include "render/filament/support/renderer.h"

#include <cstdint>
#include <memory>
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

    // ========================================================
    // Initialization and lifecycle
    // ========================================================

    bool initialize(
        Renderer& renderer,
        const CameraConfig& config,
        std::string& error
    );

    void reset() noexcept;

    // ========================================================
    // Existing synchronous camera acquisition
    // ========================================================

    bool capture(
        const mjModel* model,
        mjData* data,
        const CameraCaptureRequest& request,
        const Renderer::View& sceneView,
        std::vector<std::uint8_t>& pixels,
        double& acquisitionTimeMs,
        std::string& error
    );

    // ========================================================
    // F1 ASYNCHRONOUS CAMERA ACQUISITION
    // ========================================================

    using ReadbackPool =
        ::f1::CameraReadbackPool;

    struct AsyncCapture {

        AsyncCapture() = default;

        AsyncCapture(const AsyncCapture&) = delete;

        AsyncCapture& operator=(
            const AsyncCapture&
        ) = delete;

        AsyncCapture(AsyncCapture&&) = delete;

        AsyncCapture& operator=(
            AsyncCapture&&
        ) = delete;

        // Reserved preallocated GPU destination buffer.

        ReadbackPool::Submission reservation{};

        // Native renderer submission status.

        int submitted = 0;

        // Whether this capture owns a reservation.

        bool active = false;
    };

    // Reserve a CPU buffer and attach readback to an existing
    // camera rendering view.
    //
    // Does not submit another rendering frame.
    //
    // The AsyncCapture object must remain alive and stationary
    // until Renderer::Render() returns.

    [[nodiscard]] bool beginAsyncReadback(
        Renderer::View& cameraView,
        double timestamp,
        std::uint64_t sequence,
        AsyncCapture& capture,
        std::string& error
    );

    // Finalize submission after Renderer::Render() returns.
    //
    // Cancels unsubmitted reservations, including skipped frames.

    void finishAsyncReadback(
        AsyncCapture& capture
    );

    // Consume a completed RGBA frame and convert it to RGB8.
    //
    // Returns false when no completed frame is available
    // or image conversion fails.

    [[nodiscard]] bool consumeAsyncFrame(
        std::vector<std::uint8_t>& pixels,
        double& timestamp,
        std::uint64_t& sequence,
        std::string& error
    );

    // Discard outdated frames during simulation reset.

    void resetAsyncReadback();

    // Obtain readback buffer and acquisition statistics.

    ReadbackPool::Statistics
    asyncStatistics() const;

    // ========================================================
    // Renderer status
    // ========================================================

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

    // ========================================================
    // Asynchronous readback storage
    // ========================================================

    std::unique_ptr<ReadbackPool> readbackPool_;
};

}  // namespace mujoco::studio