#pragma once

#include "SensorTypes.h"

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

class PointCloudConverter
{
public:

    using PointT = pcl::PointXYZ;

    using PointCloud = pcl::PointCloud<PointT>;

    // Convert LiDAR measurements into PCL format.
    static bool convert(
        const LiDARData& measurement,
        PointCloud& output
    );
};
