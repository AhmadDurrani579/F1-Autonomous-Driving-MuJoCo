#pragma once

#include "ObstacleTypes.h"
#include "PointCloudConverter.h"
#include "../geometry/ExtendedClusterPartition.h"
#include "../geometry/WorldObstacleSnapshot.h"
#include "../planning/Phase68Config.h"
#include <limits>
#include <cstdio>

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
            f1::Phase68Config::enabled()
                ? std::numeric_limits<int>::max()
                : config_.maxClusterSize);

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

        std::size_t extendedGroups=0, extendedPieces=0;
        auto appendCluster = [&](const auto& indices,
                                 const f1::LocalObstacleBounds* bounds,
                                 bool extended) {
            ObstacleCluster cluster;
            cluster.id=static_cast<std::uint32_t>(clusters.size());
            cluster.indices=indices;
            cluster.pointCount=indices.size();
            cluster.extendedFragment=extended;

            Eigen::Vector4f centroid;
            pcl::compute3DCentroid(*cloud,indices,centroid);
            cluster.centroid=centroid.head<3>();
            if (bounds) {
                const auto& lo=bounds->minimum;const auto& hi=bounds->maximum;
                cluster.minPoint=Eigen::Vector3f(float(lo.x),float(lo.y),float(lo.z));
                cluster.maxPoint=Eigen::Vector3f(float(hi.x),float(hi.y),float(hi.z));
            } else {
                Eigen::Vector4f minPoint,maxPoint;
                pcl::getMinMax3D(*cloud,indices,minPoint,maxPoint);
                cluster.minPoint=minPoint.head<3>();
                cluster.maxPoint=maxPoint.head<3>();
            }
            cluster.dimensions=cluster.maxPoint-cluster.minPoint;
            cluster.distance=std::hypot(cluster.centroid.x(),cluster.centroid.y());
            statistics_.clusteredPoints+=cluster.pointCount;
            clusters.push_back(std::move(cluster));
        };
        for (const auto& group : groups) {
            if (group.indices.empty()) continue;
            if (!f1::Phase68Config::enabled()) {
                appendCluster(group.indices,nullptr,false);
                continue;
            }
            constexpr auto capacity=f1::WorldObstacleSnapshot::kMaxObstacles;
            if (clusters.size()>=capacity) {clusters.clear();return false;}
            std::vector<f1::ExtendedClusterPartition::Piece> pieces;
            if (!f1::ExtendedClusterPartition::partition(
                    *cloud,group.indices,config_.tolerance,
                    capacity-clusters.size(),pieces)) {
                clusters.clear();
                std::fprintf(stderr,"[F1 CLUSTER PARTITION] capacity or input failure\n");
                return false;
            }
            if (pieces.front().extended) {
                ++extendedGroups;extendedPieces+=pieces.size();
            }
            for (const auto& piece:pieces)
                appendCluster(piece.indices,&piece.bounds,piece.extended);
        }
        if (f1::Phase68Config::enabled() && extendedGroups) {
            std::printf("[F1 CLUSTER PARTITION] groups=%zu pieces=%zu clusters=%zu points=%zu\n",
                        extendedGroups,extendedPieces,clusters.size(),statistics_.clusteredPoints);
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
