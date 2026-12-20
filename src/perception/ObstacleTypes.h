#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <cstdint>
#include <vector>

struct ClusterConfig
{
    double tolerance = 0.5;

    int minClusterSize = 5;

    int maxClusterSize = 10000;
};

struct ObstacleCluster
{
    // Temporary ID within the current scan.
    std::uint32_t id = 0;

    // Indices into the non-ground point cloud.
    std::vector<int> indices;

    std::size_t pointCount = 0;

    // Cluster position in the input cloud frame.
    Eigen::Vector3f centroid =
        Eigen::Vector3f::Zero();

    // Axis-aligned bounding box.
    Eigen::Vector3f minPoint =
        Eigen::Vector3f::Zero();

    Eigen::Vector3f maxPoint =
        Eigen::Vector3f::Zero();

    Eigen::Vector3f dimensions =
        Eigen::Vector3f::Zero();

    // Horizontal distance from sensor origin.
    float distance = 0.0f;
    bool extendedFragment = false;
};

struct ClusterStatistics
{
    std::size_t inputPoints = 0;

    std::size_t clusterCount = 0;

    std::size_t clusteredPoints = 0;

    std::size_t unclusteredPoints = 0;

    double processingTimeMs = 0.0;

    bool valid = false;
};
