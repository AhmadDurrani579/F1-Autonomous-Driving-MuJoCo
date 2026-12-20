#pragma once

#include "CameraConfig.h"
#include "CameraFrame.h"

#include <mujoco/mujoco.h>

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

// ============================================================
// Camera capture request
// ============================================================

struct CameraCaptureRequest {

    int cameraId = -1;

    int width = 0;
    int height = 0;

    double timestamp = 0.0;

    std::uint64_t sequence = 0;
    std::uint64_t generation = 0;
};

// ============================================================
// Camera sensor
// ============================================================

class CameraSensor {

public:

    CameraSensor() = default;

    CameraSensor(const CameraSensor&) = delete;

    CameraSensor& operator=(
        const CameraSensor&) = delete;

    bool initialize(
        const mjModel* model,
        const CameraConfig& config,
        std::string& error
    );

    void reset() noexcept;

    std::optional<CameraCaptureRequest>
    beginCapture(double simulationTime);

    bool completeCapture(
        const CameraCaptureRequest& request,
        std::vector<std::uint8_t>&& pixels,
        double acquisitionTimeMs,
        CameraFrame& frame,
        std::string& error
    );

    void cancelCapture(
        const CameraCaptureRequest& request
    ) noexcept;

    bool isInitialized() const noexcept;

    int cameraId() const noexcept;

    const CameraConfig& config() const noexcept;

    std::uint64_t frameCount() const noexcept;

private:

    // MuJoCo camera binding

    const mjModel* model_ = nullptr;

    int cameraId_ = -1;

    CameraConfig config_;

    // Sensor state

    bool initialized_ = false;

    std::uint64_t frameCount_ = 0;

    std::uint64_t nextSequence_ = 1;

    std::uint64_t generation_ = 0;

    // Acquisition timing

    double nextCaptureTime_ = 0.0;

    double lastCaptureTime_ = -1.0;

    // At most one outstanding capture

    std::optional<CameraCaptureRequest>
        pendingCapture_;
};