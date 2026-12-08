#pragma once

#include "LiDARConfig.h"
#include "SensorTypes.h"

#include <vector>
#include <cstddef>
#include <string>

class LiDARScanPattern {
public:
    LiDARScanPattern() = default;

    bool initialize(
        const LiDARScanningConfig& config,
        std::string& error
    );

    void reset();

    bool isInitialized() const;

    std::size_t rayCount() const;

    int verticalChannels() const;

    int horizontalSamples() const;

    const std::vector<Vector3>& directions() const;

    const std::vector<double>& azimuthAngles() const;

    const std::vector<double>& elevationAngles() const;

private:
    LiDARScanningConfig config_;

    std::vector<Vector3> directions_;

    std::vector<double> azimuthAngles_;

    std::vector<double> elevationAngles_;

    bool initialized_ = false;

    void generateAngles();

    void generateDirections();

    static double degreesToRadians(double degrees);
};