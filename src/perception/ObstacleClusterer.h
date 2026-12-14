#pragma once

#include "ObstacleTypes.h"
#include "PointCloudConverter.h"

#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/common/centroid.h>
#include <pcl/common/common.h>
#include <pcl/common/point_tests.h>

#include <chrono>
#include <cmath>
#include <utility>

class ObstacleClusterer
{
public:

    using PointCloud =
        PointCloudConverter::PointCloud;

    using PointT =
        PointCloud::PointType;

    bool initialize(const ClusterConfig& config)
    {
        initialized_ = false;

        statistics_ = ClusterStatistics{};

        if (!std::isfinite(config.tolerance) ||
            config.tolerance <= 0.0 ||
            config.minClusterSize <= 0 ||
            config.maxClusterSize <
                config.minClusterSize) {

            return false;
        }

        config_ = config;

        tree_ =
            pcl::make_shared<
                pcl::search::KdTree<PointT>>();

        extractor_.setSearchMethod(tree_);

        extractor_.setClusterTolerance(
            config_.tolerance);

        extractor_.setMinClusterSize(
            config_.minClusterSize);

        extractor_.setMaxClusterSize(
            config_.maxClusterSize);

        initialized_ = true;

        return true;
    }

    bool extract(
        const PointCloud::ConstPtr& cloud,
        std::vector<ObstacleCluster>& clusters)
    {
        clusters.clear();

        statistics_ = ClusterStatistics{};

        if (!initialized_ || !cloud) {
            return false;
        }

        using Clock = std::chrono::steady_clock;

        const auto startTime = Clock::now();

        statistics_.inputPoints = cloud->size();

        // An empty cloud is a valid result.

        if (cloud->empty()) {

            statistics_.valid = true;

            return true;
        }

        // KD-Tree requires finite coordinates.

        for (const auto& point : cloud->points) {

            if (!pcl::isFinite(point)) {
                return false;
            }
        }

        tree_->setInputCloud(cloud);

        extractor_.setInputCloud(cloud);

        std::vector<pcl::PointIndices> groups;

        extractor_.extract(groups);

        clusters.reserve(groups.size());

        for (const auto& group : groups) {

            if (group.indices.empty()) {
                continue;
            }

            ObstacleCluster cluster;

            cluster.id =
                static_cast<std::uint32_t>(
                    clusters.size());

            cluster.indices = group.indices;

            cluster.pointCount =
                group.indices.size();

            Eigen::Vector4f centroid;

            pcl::compute3DCentroid(
                *cloud,
                group.indices,
                centroid
            );

            cluster.centroid =
                centroid.head<3>();

            Eigen::Vector4f minPoint;
            Eigen::Vector4f maxPoint;

            pcl::getMinMax3D(
                *cloud,
                group.indices,
                minPoint,
                maxPoint
            );

            cluster.minPoint =
                minPoint.head<3>();

            cluster.maxPoint =
                maxPoint.head<3>();

            cluster.dimensions =
                cluster.maxPoint -
                cluster.minPoint;

            cluster.distance =
                std::hypot(
                    cluster.centroid.x(),
                    cluster.centroid.y()
                );

            statistics_.clusteredPoints +=
                cluster.pointCount;

            clusters.push_back(
                std::move(cluster));
        }

        statistics_.clusterCount =
            clusters.size();

        statistics_.unclusteredPoints =
            statistics_.inputPoints -
            statistics_.clusteredPoints;

        statistics_.processingTimeMs =
            std::chrono::duration<
                double, std::milli>(
                    Clock::now() - startTime
                ).count();

        statistics_.valid = true;

        return true;
    }

    const ClusterStatistics& statistics() const
    {
        return statistics_;
    }

private:

    bool initialized_ = false;

    ClusterConfig config_;

    ClusterStatistics statistics_;

    typename pcl::search::KdTree<PointT>::Ptr
        tree_;

    pcl::EuclideanClusterExtraction<PointT>
        extractor_;
};
