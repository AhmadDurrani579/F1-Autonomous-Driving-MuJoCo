#include "CameraSensor.h"

#include <algorithm>
#include <cmath>
#include <utility>

// ============================================================
// Capture request comparison
// ============================================================

namespace {

bool sameRequest(
    const CameraCaptureRequest& a,
    const CameraCaptureRequest& b
) noexcept {

    return a.sequence == b.sequence &&
           a.generation == b.generation &&
           a.cameraId == b.cameraId &&
           a.timestamp == b.timestamp &&
           a.width == b.width &&
           a.height == b.height;
}

}

// ============================================================
// Camera initialization
// ============================================================

bool CameraSensor::initialize(
    const mjModel* model,
    const CameraConfig& config,
    std::string& error)
{
    reset();

    initialized_ = false;
    model_ = nullptr;
    cameraId_ = -1;

    error.clear();

    if (model == nullptr) {

        error = "Camera received a null MuJoCo model";

        return false;
    }

    if (!config.validate(error)) {

        return false;
    }

    if (!config.enabled) {

        error = "Camera is disabled";

        return false;
    }

    const int id = mj_name2id(
        model,
        mjOBJ_CAMERA,
        config.name.c_str()
    );

    if (id < 0 || id >= model->ncam) {

        error =
            "Camera not found: " + config.name;

        return false;
    }

    // Verify that the camera is fixed to its mounting body.

    if (model->cam_mode[id] != mjCAMLIGHT_FIXED) {

        error = "Camera must use fixed mode";

        return false;
    }

    // Verify XML and YAML field of view consistency.

    const double modelFov =
        model->cam_fovy[id];

    if (!std::isfinite(modelFov) ||

        std::abs(
            modelFov - config.verticalFovDeg
        ) > 0.001) {

        error =
            "Camera XML and YAML field of view mismatch";

        return false;
    }

    config_ = config;

    model_ = model;

    cameraId_ = id;

    initialized_ = true;

    return true;
}

// ============================================================
// Camera reset
// ============================================================

void CameraSensor::reset() noexcept
{
    ++generation_;

    frameCount_ = 0;

    nextSequence_ = 1;

    nextCaptureTime_ = 0.0;

    lastCaptureTime_ = -1.0;

    pendingCapture_.reset();
}

// ============================================================
// Capture scheduling
// ============================================================

std::optional<CameraCaptureRequest>
CameraSensor::beginCapture(double simulationTime)
{
    if (!initialized_ ||

        !std::isfinite(simulationTime) ||

        simulationTime < 0.0) {

        return std::nullopt;
    }

    // Detect a simulation time rewind.

    if (lastCaptureTime_ >= 0.0 &&

        simulationTime < lastCaptureTime_ - 1e-9) {

        reset();
    }

    // Only one outstanding capture is permitted.

    if (pendingCapture_) {

        return std::nullopt;
    }

    const double period =
        config_.framePeriod();

    if (period <= 0.0) {

        return std::nullopt;
    }

    // Anchor the schedule to the first acquisition.

    if (lastCaptureTime_ < 0.0) {

        nextCaptureTime_ = simulationTime;
    }

    if (simulationTime + 1e-9 <
            nextCaptureTime_) {

        return std::nullopt;
    }

    CameraCaptureRequest request;

    request.cameraId = cameraId_;

    request.width = config_.width;
    request.height = config_.height;

    request.timestamp = simulationTime;

    request.sequence = nextSequence_++;

    request.generation = generation_;

    pendingCapture_ = request;

    lastCaptureTime_ = simulationTime;

    // Advance the original schedule.
    // Skip missed frames instead of issuing a burst.

    const double elapsed =
        std::max(
            0.0,
            simulationTime - nextCaptureTime_
        );

    const double periods =
        std::floor(elapsed / period) + 1.0;

    nextCaptureTime_ += periods * period;

    return request;
}

// ============================================================
// Complete RGB frame acquisition
// ============================================================

bool CameraSensor::completeCapture(
    const CameraCaptureRequest& request,
    std::vector<std::uint8_t>&& pixels,
    double acquisitionTimeMs,
    CameraFrame& frame,
    std::string& error)
{
    error.clear();

    if (!initialized_ || !pendingCapture_) {

        error = "No pending camera capture";

        return false;
    }

    if (!sameRequest(request, *pendingCapture_)) {

        error = "Stale or mismatched camera capture";

        return false;
    }

    // Consume this request even if its image is invalid.

    pendingCapture_.reset();

    if (pixels.size() != config_.frameSizeBytes()) {

        error = "Incorrect RGB image buffer size";

        return false;
    }

    if (!std::isfinite(acquisitionTimeMs) ||

        acquisitionTimeMs < 0.0) {

        error = "Invalid camera acquisition duration";

        return false;
    }

    CameraFrame candidate;

    candidate.timestamp = request.timestamp;

    candidate.sequence = request.sequence;

    candidate.frameId = config_.frameId;

    candidate.width = request.width;
    candidate.height = request.height;

    candidate.channels = 3;

    candidate.encoding = config_.encoding;

    candidate.acquisitionTimeMs =
        acquisitionTimeMs;

    candidate.pixels = std::move(pixels);

    candidate.valid = true;

    if (!candidate.isValid()) {

        error = "Invalid completed camera frame";

        return false;
    }

    frame = std::move(candidate);

    ++frameCount_;

    return true;
}

// ============================================================
// Capture cancellation
// ============================================================

void CameraSensor::cancelCapture(
    const CameraCaptureRequest& request
) noexcept
{
    if (pendingCapture_ &&

        sameRequest(request, *pendingCapture_)) {

        pendingCapture_.reset();
    }
}

// ============================================================
// Getters
// ============================================================

bool CameraSensor::isInitialized() const noexcept
{
    return initialized_;
}

int CameraSensor::cameraId() const noexcept
{
    return cameraId_;
}

const CameraConfig&
CameraSensor::config() const noexcept
{
    return config_;
}

std::uint64_t CameraSensor::frameCount() const noexcept
{
    return frameCount_;
}