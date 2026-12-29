#pragma once

// Experimental visualisation-only association. These matches are not a
// collision detector, an obstacle-avoidance command, or a safety guarantee.
// Positions and pose must be recorded at acquisition time, not reconstructed
// using the car's current pose. All coordinates use MuJoCo conventions.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace f1::fusion {

struct Point3 { double x = 0, y = 0, z = 0; };
struct Rect { double left = 0, top = 0, right = 0, bottom = 0; };

struct CameraFrame {
    std::uint64_t generation = 0;
    std::uint64_t sequence = 0;
    double timestamp = 0;
    Point3 position{};
    std::array<double, 9> cameraToWorld{};  // row-major
    double verticalFovDeg = 0;
    int width = 0;
    int height = 0;
};

struct Detection { Rect bounds{}; double confidence = 0; int classId = 0; };
struct DetectionFrame {
    std::uint64_t generation = 0;
    std::uint64_t sequence = 0;
    double timestamp = 0;
    std::vector<Detection> detections;
};

struct Cluster { std::uint32_t id = 0; std::array<Point3, 8> corners{}; int classId = -1; double confidence = 0; };
struct ClusterFrame {
    std::uint64_t generation = 0;
    double timestamp = 0;
    std::vector<Cluster> clusters;
    // Populated only in opt-in diagnostic mode. Bounded per scan.
    std::uint64_t diagnosticSequence = 0;
    std::vector<Point3> diagnosticSensorPoints;
    std::vector<Point3> diagnosticProcessedPoints;
};

struct Options {
    double maxSensorSkew = 0.10;       // simulation seconds, initial diagnostic setting
    double maxAge = 0.20;              // simulation seconds
    double minConfidence = 0.50;
    bool allowMulticlass = false;
    double minClusterCoverage = 0.50;  // fraction of projected cluster inside detection
    double minIoU = 0.05;
    double nearPlane = 0.05;           // metres; near-plane intersections are rejected
};

struct Match {
    std::size_t clusterIndex = 0;
    std::size_t detectionIndex = 0;
    std::uint32_t clusterId = 0;
    Rect projectedCluster{};
    double iou = 0;
};

enum class Status { Ok, InvalidInput, FrameMismatch, Stale, TooManyInputs };
struct Result { Status status = Status::InvalidInput; std::vector<Match> matches; };

inline bool finitePoint(const Point3& p) noexcept {
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

inline bool validRect(const Rect& r) noexcept {
    return std::isfinite(r.left) && std::isfinite(r.top) &&
           std::isfinite(r.right) && std::isfinite(r.bottom) &&
           r.left >= 0 && r.top >= 0 && r.right <= 1 && r.bottom <= 1 &&
           r.left < r.right && r.top < r.bottom;
}

inline bool validCamera(const CameraFrame& camera) noexcept {
    if (!finitePoint(camera.position) || camera.width <= 0 || camera.height <= 0 ||
        !std::isfinite(camera.timestamp) || camera.timestamp < 0 ||
        !std::isfinite(camera.verticalFovDeg) || camera.verticalFovDeg <= 0 ||
        camera.verticalFovDeg >= 179) return false;
    for (double value : camera.cameraToWorld) if (!std::isfinite(value)) return false;
    // Reject malformed rotations instead of projecting with an arbitrary matrix.
    const auto& r = camera.cameraToWorld;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            double dot = 0;
            for (int k = 0; k < 3; ++k) dot += r[3*k+i] * r[3*k+j];
            if (std::abs(dot - (i == j ? 1.0 : 0.0)) > 1e-3) return false;
        }
    }
    const double determinant = r[0]*(r[4]*r[8] - r[5]*r[7]) -
                               r[1]*(r[3]*r[8] - r[5]*r[6]) +
                               r[2]*(r[3]*r[7] - r[4]*r[6]);
    if (std::abs(determinant - 1.0) > 1e-3) return false;
    return true;
}

// Conservative projection: skip boxes crossing the near plane. Drawing a partial
// box without clipping the actual 3D edges can create a large false match.
inline bool projectCluster(const CameraFrame& camera, const Cluster& cluster,
                           double nearPlane, Rect& result) noexcept {
    if (!validCamera(camera) || !std::isfinite(nearPlane) || nearPlane <= 0) return false;
    constexpr double pi = 3.14159265358979323846;
    const double tanY = std::tan(camera.verticalFovDeg * pi / 360.0);
    const double tanX = tanY * static_cast<double>(camera.width) / camera.height;
    if (!std::isfinite(tanX) || !std::isfinite(tanY) || tanX <= 0 || tanY <= 0) return false;
    double left = 1e100, top = 1e100, right = -1e100, bottom = -1e100;
    const auto& r = camera.cameraToWorld;
    for (const Point3& p : cluster.corners) {
        if (!finitePoint(p)) return false;
        const double dx = p.x - camera.position.x, dy = p.y - camera.position.y,
                     dz = p.z - camera.position.z;
        const double x = r[0]*dx + r[3]*dy + r[6]*dz;
        const double y = r[1]*dx + r[4]*dy + r[7]*dz;
        const double depth = -(r[2]*dx + r[5]*dy + r[8]*dz);
        if (!std::isfinite(depth) || depth <= nearPlane) return false;
        const double u = 0.5 + x / (2 * depth * tanX);
        const double v = 0.5 - y / (2 * depth * tanY);
        if (!std::isfinite(u) || !std::isfinite(v)) return false;
        left = std::min(left, u); right = std::max(right, u);
        top = std::min(top, v); bottom = std::max(bottom, v);
    }
    Rect clipped{std::clamp(left, 0.0, 1.0), std::clamp(top, 0.0, 1.0),
                 std::clamp(right, 0.0, 1.0), std::clamp(bottom, 0.0, 1.0)};
    if (!validRect(clipped)) return false;
    result = clipped;
    return true;
}

// Results belong to the exact captured camera sequence and reset generation.
// LiDAR is allowed a bounded timestamp skew, not an unbounded latest snapshot.
inline Result associate(const CameraFrame& camera, const DetectionFrame& detected,
                        const ClusterFrame& lidar, double nowSim,
                        const Options& options = {}) {
    Result result;
    const auto validFraction = [](double v) { return std::isfinite(v) && v >= 0 && v <= 1; };
    if (!validCamera(camera) || !std::isfinite(nowSim) || nowSim < 0 ||
        !std::isfinite(detected.timestamp) || detected.timestamp < 0 ||
        !std::isfinite(lidar.timestamp) || lidar.timestamp < 0 ||
        !std::isfinite(options.maxSensorSkew) || options.maxSensorSkew < 0 ||
        !std::isfinite(options.maxAge) || options.maxAge < 0 ||
        !validFraction(options.minConfidence) || !validFraction(options.minClusterCoverage) ||
        !validFraction(options.minIoU) || !std::isfinite(options.nearPlane) || options.nearPlane <= 0)
        return result;
    if (camera.generation != detected.generation || camera.generation != lidar.generation ||
        camera.sequence != detected.sequence || std::abs(camera.timestamp - detected.timestamp) > 1e-6) {
        result.status = Status::FrameMismatch; return result;
    }
    const double cameraAge = nowSim - camera.timestamp, lidarAge = nowSim - lidar.timestamp;
    if (cameraAge < -1e-6 || lidarAge < -1e-6 || cameraAge > options.maxAge ||
        lidarAge > options.maxAge || std::abs(camera.timestamp - lidar.timestamp) > options.maxSensorSkew) {
        result.status = Status::Stale; return result;
    }
    if (detected.detections.size() > 128 || lidar.clusters.size() > 256) {
        result.status = Status::TooManyInputs; return result;
    }
    std::vector<Match> candidates;
    for (std::size_t i = 0; i < lidar.clusters.size(); ++i) {
        Rect projected;
        if (!projectCluster(camera, lidar.clusters[i], options.nearPlane, projected)) continue;
        const double areaA = (projected.right - projected.left) * (projected.bottom - projected.top);
        for (std::size_t j = 0; j < detected.detections.size(); ++j) {
            const auto& detection = detected.detections[j];
            if ((detection.classId != 0 && !(options.allowMulticlass &&
                (detection.classId == 1 || detection.classId == 2))) || !std::isfinite(detection.confidence) ||
                detection.confidence < options.minConfidence || detection.confidence > 1 ||
                !validRect(detection.bounds)) continue;
            const Rect& b = detection.bounds;
            const double iw = std::max(0.0, std::min(projected.right, b.right) - std::max(projected.left, b.left));
            const double ih = std::max(0.0, std::min(projected.bottom, b.bottom) - std::max(projected.top, b.top));
            const double intersection = iw * ih;
            const double areaB = (b.right - b.left) * (b.bottom - b.top);
            const double iou = intersection / (areaA + areaB - intersection);
            if (intersection / areaA >= options.minClusterCoverage && iou >= options.minIoU)
                candidates.push_back({i, j, lidar.clusters[i].id, projected, iou});
        }
    }
    std::stable_sort(candidates.begin(), candidates.end(),
                     [](const Match& a, const Match& b) { return a.iou > b.iou; });
    std::vector<bool> usedCluster(lidar.clusters.size(), false), usedDetection(detected.detections.size(), false);
    for (const auto& match : candidates) {
        if (!usedCluster[match.clusterIndex] && !usedDetection[match.detectionIndex]) {
            usedCluster[match.clusterIndex] = true;
            usedDetection[match.detectionIndex] = true;
            result.matches.push_back(match);
        }
    }
    result.status = Status::Ok;
    return result;
}

}  // namespace f1::fusion
