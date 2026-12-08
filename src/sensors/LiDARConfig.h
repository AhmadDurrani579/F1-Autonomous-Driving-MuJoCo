#pragma once

#include <string>
#include <cstddef>

struct LiDARHardwareConfig {
    std::string manufacturer = "Ouster";
    std::string model = "OS1-64";
    std::string siteName = "lidar_link";
    std::string frameId = "lidar_link";
};

struct LiDARScanningConfig {
    int verticalChannels = 64;
    int horizontalSamples = 512;

    double horizontalFovDeg = 360.0;

    double verticalMinDeg = -22.5;
    double verticalMaxDeg = 22.5;

    double frequencyHz = 10.0;

    std::size_t rayCount() const;

    double horizontalResolutionDeg() const;

    double verticalResolutionDeg() const;

    double scanPeriod() const;
};

struct LiDARRangeConfig {
    double minM = 0.5;
    double maxM = 200.0;
};

struct LiDARNoiseConfig {
    bool enabled = false;
    double rangeStddevM = 0.01;
};

struct LiDARFilteringConfig {
    bool excludeEgoVehicle = true;
};

struct LiDARRecordingConfig {
    bool enabled = false;
    std::string directory = "logs/lidar";
};

struct LiDARVisualizationConfig {
    bool enabled = true;
    double pointSize = 2.0;
    std::string colorMode = "range";
};

struct LiDARConfig {
    bool enabled = true;

    LiDARHardwareConfig hardware;
    LiDARScanningConfig scanning;
    LiDARRangeConfig range;
    LiDARNoiseConfig noise;
    LiDARFilteringConfig filtering;
    LiDARRecordingConfig recording;
    LiDARVisualizationConfig visualization;

    bool loadFromYaml(
        const std::string& filePath,
        std::string& error
    );

    bool validate(std::string& error) const;
};