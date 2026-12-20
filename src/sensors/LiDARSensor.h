
#include <array>
#include <memory>
#pragma once

#include "LiDARConfig.h"
#include "LiDARScanPattern.h"
#include "SensorTypes.h"
#include "../geometry/TrackCorridorPrior.h"

#include <mujoco/mujoco.h>

#include <vector>
#include <array>
#include <string>
#include <cstdint>
#include <cstddef>

class LiDARSensor {

private:

    struct RayDataDeleter {
        void operator()(mjData* d) const {
            if (d) {
                mj_deleteData(d);
            }
        }
    };

    std::array<
        std::unique_ptr<mjData, RayDataDeleter>,
        3
    > parallelRayData_;


public:
    LiDARSensor() = default;

    bool initialize(
        const mjModel* model,
        const LiDARConfig& config,
        std::string& error
    );
    const LiDARScanPose& latestScanPose() const
    {
        return latestScanPose_;
    }

    void reset();

    bool read(
        mjData* data,
        double timestamp,
        LiDARData& measurement
    );

    bool isInitialized() const;

    std::uint64_t sampleCount() const;

    double frequency() const;

    std::size_t rayCount() const;

    const LiDARConfig& config() const;

    const std::string& lastError() const;

private:
    // MuJoCo model and mounting information

    const mjModel* model_ = nullptr;

    int siteId_ = -1;
    int bodyId_ = -1;

    // Sensor configuration and scanning pattern

    LiDARConfig config_;
    LiDARScanPattern scanPattern_;
    std::unique_ptr<f1::TrackCorridorPrior> cruiseRoute_;

    // Acquisition buffers

    std::vector<mjtNum> worldDirections_;
    std::vector<mjtNum> rayDistances_;
    std::vector<int> geometryIds_;

    std::array<mjtByte, mjNGROUP> geometryGroups_{};

    // Sensor state

    bool initialized_ = false;

    std::uint64_t sampleCount_ = 0;

    std::string lastError_;
    LiDARScanPose latestScanPose_;

    bool captureScanPose(
        const mjData* data,
        double timestamp
    );

    // Internal functions

    bool resolveMountingSite(std::string& error);

    bool configureGeometryFilter(std::string& error);

    void allocateBuffers();

    bool transformDirections(const mjData* data);

    bool performRaycasting(mjData* data);

    void generatePointCloud(LiDARData& measurement);
};