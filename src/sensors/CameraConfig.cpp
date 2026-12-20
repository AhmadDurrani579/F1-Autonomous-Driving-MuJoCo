#include "CameraConfig.h"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <exception>
#include <utility>

// ============================================================
// Image calculations
// ============================================================

std::size_t CameraConfig::pixelCount() const
{
    if (width <= 0 || height <= 0 ||
        width > 4096 || height > 2160) {

        return 0;
    }

    return static_cast<std::size_t>(width) *
           static_cast<std::size_t>(height);
}

std::size_t CameraConfig::frameSizeBytes() const
{
    if (encoding != "rgb8") {
        return 0;
    }

    constexpr std::size_t channels = 3;

    return pixelCount() * channels;
}

// ============================================================
// Acquisition frequency
// ============================================================

double CameraConfig::framePeriod() const
{
    if (!std::isfinite(frequencyHz) ||
        frequencyHz < 1.0 ||
        frequencyHz > 60.0) {

        return 0.0;
    }

    return 1.0 / frequencyHz;
}

// ============================================================
// Horizontal field of view
// ============================================================

double CameraConfig::horizontalFovDeg() const
{
    if (pixelCount() == 0 ||
        !std::isfinite(verticalFovDeg) ||
        verticalFovDeg <= 0.0 ||
        verticalFovDeg >= 180.0) {

        return 0.0;
    }

    constexpr double pi =
        3.14159265358979323846;

    const double aspectRatio =
        static_cast<double>(width) /
        static_cast<double>(height);

    const double verticalFovRad =
        verticalFovDeg * pi / 180.0;

    const double horizontalFovRad =
        2.0 * std::atan(
            aspectRatio *
            std::tan(verticalFovRad / 2.0)
        );

    return horizontalFovRad * 180.0 / pi;
}

// ============================================================
// Configuration validation
// ============================================================

bool CameraConfig::validate(std::string& error) const
{
    error.clear();

    if (name.empty()) {
        error = "Camera name cannot be empty";
        return false;
    }

    if (frameId.empty()) {
        error = "Camera frame ID cannot be empty";
        return false;
    }

    if (pixelCount() == 0) {
        error = "Invalid camera resolution";
        return false;
    }

    if (framePeriod() == 0.0) {
        error = "Camera frequency must be between 1 and 60 Hz";
        return false;
    }

    const double horizontalFov =
        horizontalFovDeg();

    if (!std::isfinite(horizontalFov) ||
        horizontalFov <= 0.0 ||
        horizontalFov >= 180.0) {

        error = "Invalid camera field of view";
        return false;
    }

    if (encoding != "rgb8") {
        error = "Unsupported camera encoding";
        return false;
    }

    return true;
}

// ============================================================
// YAML configuration loading
// ============================================================

bool CameraConfig::loadFromYaml(
    const std::string& filePath,
    std::string& error)
{
    error.clear();

    try {

        const YAML::Node root =
            YAML::LoadFile(filePath);

        if (!root.IsMap()) {
            error = "Camera YAML root must be a mapping";
            return false;
        }

        const YAML::Node node =
            root["camera"];

        if (!node || !node.IsMap()) {
            error = "Missing or invalid camera section";
            return false;
        }

        CameraConfig candidate;

        candidate.enabled =
            node["enabled"].as<bool>();

        candidate.name =
            node["name"].as<std::string>();

        candidate.frameId =
            node["frame_id"].as<std::string>();

        candidate.width =
            node["width"].as<int>();

        candidate.height =
            node["height"].as<int>();

        candidate.frequencyHz =
            node["frequency_hz"].as<double>();

        candidate.verticalFovDeg =
            node["vertical_fov_deg"].as<double>();

        candidate.encoding =
            node["encoding"].as<std::string>();

        if (!candidate.validate(error)) {
            return false;
        }

        *this = std::move(candidate);

        return true;

    } catch (const std::exception& exception) {

        error =
            "Camera configuration loading failed: " +
            std::string(exception.what());

        return false;
    }
}