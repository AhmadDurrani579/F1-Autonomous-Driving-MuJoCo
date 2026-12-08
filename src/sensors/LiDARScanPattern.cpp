#include "LiDARScanPattern.h"

#include <cmath>
#include <exception>

// ============================================================
// Initialization
// ============================================================

bool LiDARScanPattern::initialize(
    const LiDARScanningConfig& config,
    std::string& error)
{
    reset();
    error.clear();

    LiDARConfig validationConfig;
    validationConfig.scanning = config;

    if (!validationConfig.validate(error)) {
        return false;
    }

    config_ = config;

    try {
        generateAngles();
        generateDirections();

        initialized_ =
            directions_.size() == config_.rayCount();

        if (!initialized_) {
            error = "LiDAR direction count mismatch";
            reset();
            return false;
        }

        return true;
    }
    catch (const std::exception& exception) {
        error = "LiDAR scan pattern initialization failed: " +
                std::string(exception.what());

        reset();
        return false;
    }
}

// ============================================================
// Reset
// ============================================================

void LiDARScanPattern::reset()
{
    initialized_ = false;

    directions_.clear();
    azimuthAngles_.clear();
    elevationAngles_.clear();

    config_ = LiDARScanningConfig{};
}

// ============================================================
// Angle conversion
// ============================================================

double LiDARScanPattern::degreesToRadians(double degrees)
{
    constexpr double pi = 3.14159265358979323846;

    return degrees * pi / 180.0;
}

// ============================================================
// Angle generation
// ============================================================

void LiDARScanPattern::generateAngles()
{
    azimuthAngles_.resize(config_.horizontalSamples);
    elevationAngles_.resize(config_.verticalChannels);

    const double horizontalStep =
        config_.horizontalResolutionDeg();

    const double verticalStep =
        config_.verticalResolutionDeg();

    const double horizontalStart =
        config_.horizontalFovDeg == 360.0
            ? 0.0
            : -config_.horizontalFovDeg / 2.0;

    // Generate horizontal angles

    for (int column = 0;
         column < config_.horizontalSamples;
         ++column) {

        const double angle =
            horizontalStart + column * horizontalStep;

        azimuthAngles_[column] =
            degreesToRadians(angle);
    }

    // Generate vertical angles

    for (int ring = 0;
         ring < config_.verticalChannels;
         ++ring) {

        const double angle =
            config_.verticalMinDeg +
            ring * verticalStep;

        elevationAngles_[ring] =
            degreesToRadians(angle);
    }
}

// ============================================================
// Direction generation
// ============================================================

void LiDARScanPattern::generateDirections()
{
    directions_.resize(config_.rayCount());

    const std::size_t horizontalSamples =
        azimuthAngles_.size();

    // Cache horizontal trigonometric values

    std::vector<double> cosAzimuth(horizontalSamples);
    std::vector<double> sinAzimuth(horizontalSamples);

    for (std::size_t column = 0;
         column < horizontalSamples;
         ++column) {

        cosAzimuth[column] =
            std::cos(azimuthAngles_[column]);

        sinAzimuth[column] =
            std::sin(azimuthAngles_[column]);
    }

    // Generate direction vectors

    for (std::size_t ring = 0;
         ring < elevationAngles_.size();
         ++ring) {

        const double elevation =
            elevationAngles_[ring];

        const double horizontal =
            std::cos(elevation);

        const double z =
            std::sin(elevation);

        for (std::size_t column = 0;
             column < horizontalSamples;
             ++column) {

            const std::size_t index =
                ring * horizontalSamples + column;

            Vector3 direction;

            direction.x =
                horizontal * cosAzimuth[column];

            direction.y =
                horizontal * sinAzimuth[column];

            direction.z = z;

            directions_[index] = direction;
        }
    }
}

// ============================================================
// Accessors
// ============================================================

bool LiDARScanPattern::isInitialized() const
{
    return initialized_;
}

std::size_t LiDARScanPattern::rayCount() const
{
    return directions_.size();
}

int LiDARScanPattern::verticalChannels() const
{
    return static_cast<int>(elevationAngles_.size());
}

int LiDARScanPattern::horizontalSamples() const
{
    return static_cast<int>(azimuthAngles_.size());
}

const std::vector<Vector3>&
LiDARScanPattern::directions() const
{
    return directions_;
}

const std::vector<double>&
LiDARScanPattern::azimuthAngles() const
{
    return azimuthAngles_;
}

const std::vector<double>&
LiDARScanPattern::elevationAngles() const
{
    return elevationAngles_;
}