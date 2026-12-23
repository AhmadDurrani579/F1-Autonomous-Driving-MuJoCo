#include "CameraFilamentRenderer.h"

#include <mujoco/mjrfilament.h>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <memory>
#include <stdexcept>
namespace mujoco::studio {

// ============================================================
// Initialization
// ============================================================

bool CameraFilamentRenderer::initialize(
    Renderer& renderer,
    const CameraConfig& config,
    std::string& error)
{
    reset();

    error.clear();

    if (!config.validate(error)) {

        return false;
    }

    if (!config.enabled) {

        error = "Camera is disabled";

        return false;
    }

    renderer_ = &renderer;

    width_ = config.width;

    height_ = config.height;

    // Reuse an existing camera render target if available.

    renderTarget_ =
        renderer_->GetRenderTargetHandle(
            kTargetName
        );

    if (renderTarget_ ==
        Renderer::kInvalidRenderTarget) {

        mjrfRenderTargetConfig targetConfig;

        mjrf_defaultRenderTargetConfig(
            &targetConfig
        );

        targetConfig.width = width_;

        targetConfig.height = height_;

        targetConfig.color_format =
            mjPIXEL_FORMAT_RGBA8;

        renderTarget_ =
            renderer_->CreateRenderTarget(
                kTargetName,
                targetConfig
            );

    } else {

        renderer_->ResizeRenderTarget(
            renderTarget_,
            width_,
            height_
        );
    }

    if (renderTarget_ ==
        Renderer::kInvalidRenderTarget) {

        reset();

        error = "Camera render target initialization failed";

        return false;
    }

    const auto buffer =
        renderer_->GetPixels(renderTarget_);

    const std::size_t expectedBytes =
        static_cast<std::size_t>(width_) *
        static_cast<std::size_t>(height_) * 4;

    if (buffer.size() != expectedBytes) {

        reset();

        error = "Unexpected camera render target buffer size";

        return false;
    }

    initialized_ = true;

    return true;
}

// ============================================================
// Reset
// ============================================================

void CameraFilamentRenderer::reset() noexcept
{
    initialized_ = false;
    readbackPool_.reset();
    renderer_ = nullptr;

    renderTarget_ =
        Renderer::kInvalidRenderTarget;

    width_ = 0;

    height_ = 0;

    frameCount_ = 0;
}

// ============================================================
// Camera image acquisition
// ============================================================

bool CameraFilamentRenderer::capture(
    const mjModel* model,
    mjData* data,
    const CameraCaptureRequest& request,
    const Renderer::View& sceneView,
    std::vector<std::uint8_t>& pixels,
    double& acquisitionTimeMs,
    std::string& error)
{
    error.clear();

    acquisitionTimeMs = 0.0;

    pixels.clear();

    if (!initialized_ || renderer_ == nullptr) {

        error = "Camera renderer is not initialized";

        return false;
    }

    if (model == nullptr || data == nullptr) {

        error = "Invalid MuJoCo model or data";

        return false;
    }

    if (request.cameraId < 0 ||

        request.cameraId >= model->ncam) {

        error = "Invalid camera ID";

        return false;
    }

    if (request.width != width_ ||

        request.height != height_) {

        error = "Camera resolution mismatch";

        return false;
    }

    // Ensure the requested timestamp corresponds
    // to the simulation state being rendered.

    if (!std::isfinite(request.timestamp) ||

        !std::isfinite(data->time) ||

        std::abs(request.timestamp - data->time)
            > 1e-9) {

        error = "Camera timestamp mismatch";

        return false;
    }

    if (sceneView.scene == Renderer::kInvalidScene ||

        sceneView.scene !=
            renderer_->GetSceneHandle("studio")) {

        error = "Invalid camera world scene";

        return false;
    }

    const auto startTime =
        std::chrono::steady_clock::now();

    // ========================================================
    // Select fixed perception camera
    // ========================================================

    mjvCamera camera;

    mjv_defaultCamera(&camera);

    camera.type = mjCAMERA_FIXED;

    camera.fixedcamid = request.cameraId;

    // ========================================================
    // Configure independent rendering view
    // ========================================================

    Renderer::View view = sceneView;

    view.camera =
        mjv_camera2GLCamera(
            model,
            data,
            &camera
        );

    view.render_target = renderTarget_;

    view.draw_mode = mjDRAW_MODE_DEFAULT;

    view.readback = true;

    // Lightweight perception rendering.
    // These settings apply only to the RGB camera.

    view.shadows = false;

    view.reflections = false;

    view.post_processing = false;

    // Render across the complete offscreen target.

    view.rel_viewport[0] = 0.0f;

    view.rel_viewport[1] = 0.0f;

    view.rel_viewport[2] = 1.0f;

    view.rel_viewport[3] = 1.0f;

    // ========================================================
    // Submit GPU rendering
    // ========================================================

    Renderer::View views[1] = {view};

    const auto renderStart =
        std::chrono::steady_clock::now();

    renderer_->Render(views);

    const auto renderEnd =
        std::chrono::steady_clock::now();

    const double renderTimeMs =
        std::chrono::duration<double, std::milli>(
            renderEnd - renderStart
        ).count();
    // ========================================================
    // Retrieve RGBA image
    // ========================================================

    const auto rgba =
        renderer_->GetPixels(renderTarget_);

    const std::size_t pixelCount =
        static_cast<std::size_t>(width_) *
        static_cast<std::size_t>(height_);

    const std::size_t expectedBytes =
        pixelCount * 4;

    if (rgba.size() != expectedBytes) {

        error = "Invalid RGBA readback size";

        return false;
    }

    // ========================================================
    // Convert RGBA8 to RGB8
    // ========================================================
    const auto conversionStart =
        std::chrono::steady_clock::now();
    try {

        pixels.resize(pixelCount * 3);

    } catch (const std::exception& exception) {

        error = exception.what();

        return false;
    }

    for (std::size_t i = 0;

         i < pixelCount;

         ++i) {

        const std::size_t source = i * 4;

        const std::size_t destination = i * 3;

        pixels[destination] =
            std::to_integer<std::uint8_t>(
                rgba[source]
            );

        pixels[destination + 1] =
            std::to_integer<std::uint8_t>(
                rgba[source + 1]
            );

        pixels[destination + 2] =
            std::to_integer<std::uint8_t>(
                rgba[source + 2]
            );
    }

    const auto endTime =
        std::chrono::steady_clock::now();

    const double conversionTimeMs =
        std::chrono::duration<double, std::milli>(
            endTime - conversionStart
        ).count();

    acquisitionTimeMs =
        std::chrono::duration<double, std::milli>(
            endTime - startTime
        ).count();

    ++frameCount_;

    const char* verbose = std::getenv("F1_CAMERA_VERBOSE");

    if (verbose && verbose[0] == '1' && verbose[1] == '\0') {
        std::printf(
            "[F1 CAMERA GPU PERF] "
            "frame=%llu "
            "resolution=%dx%d "
            "render_readback_ms=%.3f "
            "conversion_ms=%.3f "
            "total_ms=%.3f\n",
            static_cast<unsigned long long>(frameCount_),
            width_,
            height_,
            renderTimeMs,
            conversionTimeMs,
            acquisitionTimeMs
        );

        std::fflush(stdout);
    }

    return true;
}

// ============================================================
// F1 ASYNCHRONOUS CAMERA READBACK
// ============================================================

bool CameraFilamentRenderer::beginAsyncReadback(
    Renderer::View& cameraView,
    double timestamp,
    std::uint64_t sequence,
    AsyncCapture& capture,
    std::string& error)
{
    error.clear();

    // Reject an already active capture.

    if (capture.active) {

        error = "Async capture already active";

        return false;
    }

    capture.submitted = 0;
    capture.reservation = {};

    // Validate camera renderer state.

    if (!initialized_ ||
        renderer_ == nullptr ||
        width_ <= 0 ||
        height_ <= 0) {

        error = "Camera renderer not initialized";

        return false;
    }

    if (cameraView.render_target != renderTarget_) {

        error = "Invalid camera readback render target";

        return false;
    }

    if (cameraView.asyncReadback.has_value()) {

        error = "Camera view already has a readback request";

        return false;
    }

    // ========================================================
    // Allocate the buffer pool only on first use.
    // ========================================================

    if (!readbackPool_) {

        try {

            readbackPool_ =
                std::make_unique<ReadbackPool>(
                    width_,
                    height_
                );

        } catch (const std::exception& exception) {

            error = exception.what();

            return false;
        }
    }

    // ========================================================
    // Reserve a preallocated RGBA destination.
    // ========================================================

    const auto reservation =
        readbackPool_->acquire(
            timestamp,
            sequence
        );

    if (!reservation) {

        // No free buffer or invalid capture metadata.
        // Do not block the rendering pipeline.

        return false;
    }

    capture.reservation = *reservation;

    capture.active = true;

    // ========================================================
    // Configure asynchronous readback.
    // ========================================================

    Renderer::View::AsyncReadback async;

    async.output =
        capture.reservation.pixels;

    async.numBytes =
        capture.reservation.numBytes;

    async.completionCallback =
        &ReadbackPool::onReadbackComplete;

    async.userData =
        capture.reservation.userData;

    async.submitted =
        &capture.submitted;

    // Disable the existing synchronous readback.

    cameraView.readback = false;

    cameraView.asyncReadback = async;

    return true;
}

// ============================================================
// Finalize asynchronous submission
// ============================================================

void CameraFilamentRenderer::finishAsyncReadback(
    AsyncCapture& capture)
{
    if (!capture.active) {

        return;
    }

    // If rendering was skipped or the native request
    // was rejected, recover the unused CPU buffer.

    if (capture.submitted == 0 &&
        readbackPool_) {

        readbackPool_->cancel(
            capture.reservation
        );
    }

    // Submitted buffers remain owned by the pool
    // until the GPU completion callback.

    capture.active = false;

    capture.reservation = {};

    capture.submitted = 0;
}

// ============================================================
// Consume completed RGBA frame
// ============================================================

bool CameraFilamentRenderer::consumeAsyncFrame(
    std::vector<std::uint8_t>& pixels,
    double& timestamp,
    std::uint64_t& sequence,
    std::string& error)
{
    error.clear();

    if (!readbackPool_) {

        return false;
    }

    try {

        const bool consumed =
            readbackPool_->consumeReady(

                [&](const ReadbackPool::FrameView& frame) {

                    const std::size_t pixelCount =
                        static_cast<std::size_t>(
                            frame.width
                        ) *
                        static_cast<std::size_t>(
                            frame.height
                        );

                    if (frame.rgba.size() !=
                        pixelCount * 4) {

                        throw std::runtime_error(
                            "Invalid async RGBA frame size"
                        );
                    }

                    // Retain vector capacity between captures.

                    pixels.resize(pixelCount * 3);

                    // ========================================
                    // Convert RGBA8 to RGB8.
                    // ========================================

                    const auto* source =
                        frame.rgba.data();

                    auto* destination =
                        pixels.data();

                    for (std::size_t i = 0;
                         i < pixelCount;
                         ++i) {

                        destination[0] = source[0];
                        destination[1] = source[1];
                        destination[2] = source[2];

                        source += 4;

                        destination += 3;
                    }

                    // Preserve the original capture metadata.

                    timestamp = frame.timestamp;

                    sequence = frame.sequence;
                }
            );

        if (!consumed) {

            return false;
        }

        ++frameCount_;

        return true;

    } catch (const std::exception& exception) {

        error = exception.what();

        return false;
    }
}

// ============================================================
// Reset outstanding camera frames
// ============================================================

void CameraFilamentRenderer::resetAsyncReadback()
{
    if (readbackPool_) {

        readbackPool_->reset();
    }
}

// ============================================================
// Readback statistics
// ============================================================

CameraFilamentRenderer::ReadbackPool::Statistics
CameraFilamentRenderer::asyncStatistics() const
{
    if (!readbackPool_) {

        return {};
    }

    return readbackPool_->statistics();
}

bool CameraFilamentRenderer::isInitialized() const noexcept
{
    return initialized_;
}

int CameraFilamentRenderer::width() const noexcept
{
    return width_;
}

int CameraFilamentRenderer::height() const noexcept
{
    return height_;
}

std::uint64_t
CameraFilamentRenderer::frameCount() const noexcept
{
    return frameCount_;
}

}  // namespace mujoco::studio