#include "LiDARConfig.h"

#include <yaml-cpp/yaml.h>
#include <cmath>
#include <exception>
#include <utility>

// ============================================================
// Scanning calculations
// ============================================================

std::size_t LiDARScanningConfig::rayCount() const
{
    if (verticalChannels <= 0 || horizontalSamples <= 0) {
        return 0;
    }

    return static_cast<std::size_t>(verticalChannels) *
           static_cast<std::size_t>(horizontalSamples);
}

double LiDARScanningConfig::horizontalResolutionDeg() const
{
    if (horizontalSamples <= 0) {
        return 0.0;
    }

    return horizontalFovDeg /
           static_cast<double>(horizontalSamples);
}

double LiDARScanningConfig::verticalResolutionDeg() const
{
    if (verticalChannels <= 1) {
        return 0.0;
    }

    return (verticalMaxDeg - verticalMinDeg) /
           static_cast<double>(verticalChannels - 1);
}

double LiDARScanningConfig::scanPeriod() const
{
    if (!std::isfinite(frequencyHz) || frequencyHz <= 0.0) {
        return 0.0;
    }

    return 1.0 / frequencyHz;
}

// ============================================================
// Configuration validation
// ============================================================

bool LiDARConfig::validate(std::string& error) const
{
    error.clear();

    // Hardware configuration

    if (hardware.manufacturer.empty()) {
        error = "LiDAR manufacturer cannot be empty";
        return false;
    }

    if (hardware.model.empty()) {
        error = "LiDAR model cannot be empty";
        return false;
    }

    if (hardware.siteName.empty()) {
        error = "LiDAR site name cannot be empty";
        return false;
    }

    if (hardware.frameId.empty()) {
        error = "LiDAR frame ID cannot be empty";
        return false;
    }

    // Scanning configuration

    if (scanning.verticalChannels < 2 ||
        scanning.verticalChannels > 128) {
        error = "Vertical channels must be between 2 and 128";
        return false;
    }

    if (scanning.horizontalSamples < 1 ||
        scanning.horizontalSamples > 4096) {
        error = "Horizontal samples must be between 1 and 4096";
        return false;
    }

    if (!std::isfinite(scanning.horizontalFovDeg) ||
        scanning.horizontalFovDeg <= 0.0 ||
        scanning.horizontalFovDeg > 360.0) {
        error = "Horizontal FOV must be within (0, 360]";
        return false;
    }

    if (!std::isfinite(scanning.verticalMinDeg) ||
        !std::isfinite(scanning.verticalMaxDeg) ||
        scanning.verticalMinDeg < -90.0 ||
        scanning.verticalMaxDeg > 90.0 ||
        scanning.verticalMinDeg >= scanning.verticalMaxDeg) {
        error = "Invalid vertical scanning angles";
        return false;
    }

    if (!std::isfinite(scanning.frequencyHz) ||
        scanning.frequencyHz <= 0.0 ||
        scanning.frequencyHz > 100.0 ||
        !std::isfinite(scanning.scanPeriod())) {
        error = "Invalid LiDAR scanning frequency";
        return false;
    }

    // Computational limits

    constexpr std::size_t maxRayCount = 262144;

    if (scanning.rayCount() > maxRayCount) {
        error = "LiDAR ray count exceeds supported limit";
        return false;
    }

    // Range configuration

    if (!std::isfinite(range.minM) ||
        !std::isfinite(range.maxM) ||
        range.minM < 0.0 ||
        range.maxM <= range.minM) {
        error = "Invalid LiDAR measurement range";
        return false;
    }

    // Noise configuration

    if (!std::isfinite(noise.rangeStddevM) ||
        noise.rangeStddevM < 0.0) {
        error = "Invalid LiDAR range noise standard deviation";
        return false;
    }

    // Recording configuration

    if (recording.enabled && recording.directory.empty()) {
        error = "LiDAR recording directory cannot be empty";
        return false;
    }

    // Visualization configuration

    if (!std::isfinite(visualization.pointSize) ||
        visualization.pointSize <= 0.0) {
        error = "Invalid LiDAR visualization point size";
        return false;
    }

    if (visualization.colorMode != "range" &&
        visualization.colorMode != "height") {
        error = "Unsupported LiDAR visualization color mode";
        return false;
    }

    return true;
}

// ============================================================
// YAML configuration loading
// ============================================================

bool LiDARConfig::loadFromYaml(
    const std::string& filePath,
    std::string& error)
{
    error.clear();

    try {
        const YAML::Node root = YAML::LoadFile(filePath);

        if (!root.IsMap()) {
            error = "LiDAR YAML root must be a mapping";
            return false;
        }

        const YAML::Node node = root["lidar"];

        if (!node || !node.IsMap()) {
            error = "Missing or invalid 'lidar' section";
            return false;
        }

        // Load into a temporary configuration.
        // Preserve the current configuration if loading fails.

        LiDARConfig candidate;

        candidate.enabled =
            node["enabled"].as<bool>();

        // ----------------------------------------------------
        // Hardware
        // ----------------------------------------------------

        const YAML::Node hardwareNode = node["hardware"];

        candidate.hardware.manufacturer =
            hardwareNode["manufacturer"].as<std::string>();

        candidate.hardware.model =
            hardwareNode["model"].as<std::string>();

        candidate.hardware.siteName =
            hardwareNode["site_name"].as<std::string>();

        candidate.hardware.frameId =
            hardwareNode["frame_id"].as<std::string>();

        // ----------------------------------------------------
        // Scanning
        // ----------------------------------------------------

        const YAML::Node scanningNode = node["scanning"];

        candidate.scanning.verticalChannels =
            scanningNode["vertical_channels"].as<int>();

        candidate.scanning.horizontalSamples =
            scanningNode["horizontal_samples"].as<int>();

        candidate.scanning.horizontalFovDeg =
            scanningNode["horizontal_fov_deg"].as<double>();

        candidate.scanning.verticalMinDeg =
            scanningNode["vertical_min_deg"].as<double>();

        candidate.scanning.verticalMaxDeg =
            scanningNode["vertical_max_deg"].as<double>();

        candidate.scanning.frequencyHz =
            scanningNode["frequency_hz"].as<double>();

        // ----------------------------------------------------
        // Measurement range
        // ----------------------------------------------------

        const YAML::Node rangeNode = node["range"];

        candidate.range.minM =
            rangeNode["min_m"].as<double>();

        candidate.range.maxM =
            rangeNode["max_m"].as<double>();

        // ----------------------------------------------------
        // Noise
        // ----------------------------------------------------

        const YAML::Node noiseNode = node["noise"];

        candidate.noise.enabled =
            noiseNode["enabled"].as<bool>();

        candidate.noise.rangeStddevM =
            noiseNode["range_stddev_m"].as<double>();

        // ----------------------------------------------------
        // Filtering
        // ----------------------------------------------------

        const YAML::Node filteringNode = node["filtering"];

        candidate.filtering.excludeEgoVehicle =
            filteringNode["exclude_ego_vehicle"].as<bool>();

        // ----------------------------------------------------
        // Recording
        // ----------------------------------------------------

        const YAML::Node recordingNode = node["recording"];

        candidate.recording.enabled =
            recordingNode["enabled"].as<bool>();

        candidate.recording.directory =
            recordingNode["directory"].as<std::string>();

        // ----------------------------------------------------
        // Visualization
        // ----------------------------------------------------

        const YAML::Node visualizationNode =
            node["visualization"];

        candidate.visualization.enabled =
            visualizationNode["enabled"].as<bool>();

        candidate.visualization.pointSize =
            visualizationNode["point_size"].as<double>();

        candidate.visualization.colorMode =
            visualizationNode["color_mode"].as<std::string>();

        // ----------------------------------------------------
        // Validate before accepting configuration
        // ----------------------------------------------------

        if (!candidate.validate(error)) {
            return false;
        }

        *this = std::move(candidate);

        return true;
    }
    catch (const YAML::Exception& exception) {
        error = "LiDAR YAML error: " +
                std::string(exception.what());

        return false;
    }
    catch (const std::exception& exception) {
        error = "LiDAR configuration error: " +
                std::string(exception.what());

        return false;
    }
}