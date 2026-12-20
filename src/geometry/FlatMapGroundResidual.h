#pragma once
#include "WorldObstacleGeometry.h"
#include <cmath>
#include <algorithm>

namespace f1 {
// Optional map-assisted correction for a verified level simulation track.
// Reclassify only whole groups of measured points consistent with the map;
// never infer ground solely from the height of a bounding box.
class FlatMapGroundResidual {
public:
    static constexpr double band=0.035;
    template<class Point>
    static double worldHeight(const Point& p,const ObstacleScanPose& pose) noexcept {
        return pose.position[2]+pose.rotation[6]*p.x+
            pose.rotation[7]*p.y+pose.rotation[8]*p.z;
    }

    template<class Cloud>
    static bool confirmed(const Cloud& ground,const ObstacleScanPose& pose) noexcept {
        if(!pose.isValid() || ground.points.size()<100) return false;
        std::size_t supported=0;
        for(const auto& p:ground.points) {
            const double h=worldHeight(p,pose);
            if(std::isfinite(h) && std::abs(h)<=band) ++supported;
        }
        return supported>=100 && supported>=ground.points.size()/4;
    }

    template<class Cloud, class Indices>
    static bool wholeGroup(const Cloud& residual,const Indices& ids,
                           const ObstacleScanPose& pose) noexcept {
        if(ids.empty() || !pose.isValid()) return false;
        for(int index:ids) {
            if(index<0 || std::size_t(index)>=residual.points.size()) return false;
            const auto& p=residual.points[std::size_t(index)];
            const double h=worldHeight(p,pose);
            if(!std::isfinite(h) || std::abs(h)>band) return false;
        }
        return true;
    }
    struct RemovalStats {
        std::size_t groups=0, points=0, extendedGroups=0;
    };

    // A partition cell is classified by its actual returns, NOT by the
    // artificial AABB expansion or connectivity to another cell.
    // A mixed cell containing any non-ground return remains fully occupied.
    template<class Cloud, class Clusters>
    static RemovalStats removeConfirmed(const Cloud& ground, const Cloud& residual,
                                         const ObstacleScanPose& pose,
                                         Clusters& clusters) {
        RemovalStats stats{};
        if (!confirmed(ground,pose)) return stats;
        const auto first=std::remove_if(clusters.begin(),clusters.end(),
            [&](const auto& cluster) {
                if (cluster.pointCount!=cluster.indices.size() ||
                    !wholeGroup(residual,cluster.indices,pose)) return false;
                ++stats.groups;
                stats.points+=cluster.pointCount;
                if (cluster.extendedFragment) ++stats.extendedGroups;
                return true;
            });
        clusters.erase(first,clusters.end());
        for (std::size_t i=0;i<clusters.size();++i)
            clusters[i].id=static_cast<std::uint32_t>(i);
        return stats;
    }
};
}
