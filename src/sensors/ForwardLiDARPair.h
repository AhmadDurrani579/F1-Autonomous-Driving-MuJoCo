#pragma once
#include "LiDARConfig.h"
#include "SensorTypes.h"
#include <cmath>
#include <algorithm>
#include <utility>
#include <cstdlib>
#include <cstring>

namespace f1 {
// A virtual co-located directional scan. Both scans are acquired from the
// same immutable simulation snapshot. Never merge organized ray grids.
struct ForwardLiDARPair {
    static LiDARConfig profile(const LiDARConfig& surround) {
        auto config = surround;
        config.hardware.model = "Virtual Forward 32";
        config.scanning.horizontalSamples = 512;
        config.scanning.verticalChannels = 32;
        config.scanning.horizontalFovDeg = 60.0;
        config.scanning.verticalMinDeg = -3.0;
        config.scanning.verticalMaxDeg = 3.0;
        // Simulation-only extended-range trial. The surrounding LiDAR and
        // its perception ROI remain unchanged; this is actual raycasting.
        const auto* adaptive=std::getenv("F1_ADAPTIVE_CRUISE");
        const auto* extended=std::getenv("F1_ADAPTIVE_LONG_RANGE");
        if(adaptive && std::strcmp(adaptive,"1")==0 &&
           extended && std::strcmp(extended,"1")==0)
            config.range.maxM=std::max(config.range.maxM,260.0);
        config.recording.enabled = false;
        config.visualization.enabled = false;
        return config;
    }

    static bool validPoints(const LiDARData& data) noexcept {
        return data.valid && data.sequence != 0 &&
               std::isfinite(data.timestamp) &&
               data.points.size() == data.validPoints &&
               data.validPoints <= data.totalRays &&
               std::isfinite(data.acquisitionTimeMs) &&
               data.acquisitionTimeMs >= 0.0;
    }

    static bool synchronized(const LiDARData& surround,
                             const LiDARScanPose& a,
                             const LiDARData& forward,
                             const LiDARScanPose& b) noexcept {
        constexpr double eps = 1e-9;
        if (!validPoints(surround) || !validPoints(forward) ||
            !a.valid || !b.valid || surround.frameId != forward.frameId ||
            forward.totalRays != 512u * 32u ||
            forward.verticalChannels != 32 ||
            forward.horizontalSamples != 512 ||
            !std::isfinite(a.timestamp) || !std::isfinite(b.timestamp) ||
            std::abs(a.timestamp-surround.timestamp)>eps ||
            std::abs(b.timestamp-forward.timestamp)>eps ||
            std::abs(a.timestamp-b.timestamp)>eps) return false;
        for (const auto& point : forward.points)
            if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
                !std::isfinite(point.z) || !std::isfinite(point.range) ||
                point.range <= 0 || point.ring >= 32 || point.column >= 512)
                return false;
        for (std::size_t i=0;i<a.position.size();++i)
            if (!std::isfinite(a.position[i]) || !std::isfinite(b.position[i]) ||
                std::abs(a.position[i]-b.position[i])>eps) return false;
        for (std::size_t i=0;i<a.rotation.size();++i)
            if (!std::isfinite(a.rotation[i]) || !std::isfinite(b.rotation[i]) ||
                std::abs(a.rotation[i]-b.rotation[i])>eps) return false;
        return true;
    }

    static bool attach(LiDARData& surround, const LiDARScanPose& a,
                       LiDARData&& forward, const LiDARScanPose& b) noexcept {
        surround.forwardPoints.clear();
        surround.forwardRayCount = 0;
        surround.forwardValid = false;
        surround.forwardRanges.clear();surround.forwardRayStatuses.clear();surround.forwardMaxRange=0;
        surround.corridorProbe={};
        if (!synchronized(surround,a,forward,b)) return false;
        surround.forwardPoints = std::move(forward.points);
        surround.forwardRayCount = forward.totalRays;
        const auto* adaptive=std::getenv("F1_ADAPTIVE_CRUISE");
        if(adaptive && std::strcmp(adaptive,"1")==0) {
            surround.forwardRanges=std::move(forward.ranges);
            surround.forwardRayStatuses=std::move(forward.rayStatuses);
            surround.forwardMaxRange=forward.rayMaximumRangeM;
            surround.corridorProbe=forward.corridorProbe;
        }
        surround.forwardValid = true;
        surround.acquisitionTimeMs += forward.acquisitionTimeMs;
        return true;
    }
};
}
