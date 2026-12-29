#include "CameraLiDARAssociation.h"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>

using namespace f1::fusion;

void require(bool condition, const char* message) {
    if (!condition) { std::cerr << "FAIL: " << message << '\n'; std::exit(1); }
    std::cout << "PASS: " << message << '\n';
}

Cluster box(double x, std::uint32_t id) {
    Cluster c;
    c.id = id;
    int i = 0;
    for (double z : {-11.0, -10.0})
        for (double y : {-0.4, 0.4})
            for (double dx : {-0.4, 0.4})
                c.corners[i++] = {x + dx, y, z};
    return c;
}

int main() {
    CameraFrame camera;
    camera.generation = 7; camera.sequence = 11; camera.timestamp = 10.0;
    camera.cameraToWorld = {1,0,0, 0,1,0, 0,0,1};
    camera.verticalFovDeg = 90; camera.width = 1920; camera.height = 1080;
    Cluster first = box(-1.3, 11), second = box(1.3, 12);
    Rect firstRect, secondRect;
    require(projectCluster(camera, first, .05, firstRect) &&
            projectCluster(camera, second, .05, secondRect) &&
            firstRect.right < secondRect.left,
            "World boxes project with correct left/right ordering");

    ClusterFrame lidar{7, 9.95, {first, second}};
    DetectionFrame detections{7, 11, 10.0, {{firstRect, .95, 0}, {secondRect, .90, 0}}};
    auto result = associate(camera, detections, lidar, 10.05);
    require(result.status == Status::Ok && result.matches.size() == 2 &&
            result.matches[0].clusterId == 11 && result.matches[1].clusterId == 12,
            "Two projected clusters match the correct detections");

    auto extra = first;
    extra.id = 99;
    lidar.clusters.push_back(extra);
    result = associate(camera, detections, lidar, 10.05);
    require(result.status == Status::Ok && result.matches.size() == 2,
            "A detection cannot be assigned to two clusters");

    auto stale = lidar;
    stale.timestamp = 9.0;
    require(associate(camera, detections, stale, 10.05).status == Status::Stale,
            "Old LiDAR data is rejected");
    require(associate(camera, detections, lidar, 10.60).status == Status::Stale,
            "Old camera results are rejected");
    require(associate(camera, detections, lidar, 9.99).status == Status::Stale,
            "Future camera frames are rejected");

    auto wrong = detections;
    ++wrong.sequence;
    require(associate(camera, wrong, lidar, 10.05).status == Status::FrameMismatch,
            "Wrong camera sequence is rejected");
    wrong = detections; ++wrong.generation;
    require(associate(camera, wrong, lidar, 10.05).status == Status::FrameMismatch,
            "Different reset generation is rejected");

    auto crossing = first;
    crossing.corners[0].z = 0.1;
    Rect unused;
    require(!projectCluster(camera, crossing, .05, unused),
            "Near-plane crossing box is rejected");
    auto behind = first;
    for (auto& p : behind.corners) p.z = 10;
    require(!projectCluster(camera, behind, .05, unused), "Box behind camera is rejected");

    auto badCamera = camera;
    badCamera.cameraToWorld[0] = std::numeric_limits<double>::quiet_NaN();
    require(associate(badCamera, detections, lidar, 10.05).status == Status::InvalidInput,
            "Non-finite camera pose is rejected");
    badCamera = camera; badCamera.cameraToWorld[0] = -1;
    require(associate(badCamera, detections, lidar, 10.05).status == Status::InvalidInput,
            "Reflected camera matrix is rejected");

    auto low = detections;
    low.detections[0].confidence = .1;
    low.detections[1].classId = 3;
    result = associate(camera, low, lidar, 10.05);
    require(result.status == Status::Ok && result.matches.empty(),
            "Low-confidence and non-car detections do not match");

    auto tooMany = lidar;
    tooMany.clusters.resize(257);
    require(associate(camera, detections, tooMany, 10.05).status == Status::TooManyInputs,
            "Input size is bounded");

    std::cout << "CAMERA LIDAR ASSOCIATION TEST PASSED\n";
}
