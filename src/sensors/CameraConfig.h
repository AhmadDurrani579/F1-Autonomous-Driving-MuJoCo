#pragma once

#include <string>
#include <cstddef>

struct CameraConfig {

    bool enabled = true;

    std::string name = "front_rgb";
    std::string frameId = "front_rgb_optical";

    int width = 1920;
    int height = 1080;

    double frequencyHz = 30.0;
    double verticalFovDeg = 45.0;

    std::string encoding = "rgb8";

    std::size_t pixelCount() const;

    std::size_t frameSizeBytes() const;

    double framePeriod() const;

    double horizontalFovDeg() const;

    bool validate(std::string& error) const;

    bool loadFromYaml(
        const std::string& filePath,
        std::string& error
    );
};