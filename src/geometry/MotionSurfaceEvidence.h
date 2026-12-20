#pragma once
#include "WorldObstacleSnapshot.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace f1 {

// Actual measured world points, not synthetic AABB corners. Fixed capacity.
struct MotionSurface {
    static constexpr std::size_t capacity=64;
    std::array<ObstaclePoint3D,capacity> points{};
    std::size_t count=0;
};

struct MotionSurfaceAssessment {
    double stationaryError=0;
    double translatedError=0;
    bool supported=false;
};

class MotionSurfaceEvidence {
public:
    bool buildMetadata(const WorldObstacleSnapshot& snapshot,
                       const ObstacleScanPose& pose) noexcept {
        valid_=snapshot.isCompleteAndFresh(snapshot.timestamp) && pose.isValid() &&
            pose.sequence==snapshot.scanSequence &&
            std::abs(pose.timestamp-snapshot.timestamp)<=1e-9 &&
            snapshot.obstacleCount<=surfaces_.size();
        sequence_=snapshot.scanSequence; timestamp_=snapshot.timestamp;
        count_=valid_?snapshot.obstacleCount:0;
        for(std::size_t i=0;i<count_;++i) surfaces_[i].count=0;
        return valid_;
    }

    template<class Clusters,class Cloud>
    bool build(const WorldObstacleSnapshot& snapshot, const ObstacleScanPose& pose,
               const Clusters& clusters, const Cloud& cloud) noexcept {
        if(!buildMetadata(snapshot,pose) || clusters.size()!=count_) {
            valid_=false; return false;
        }
        for(std::size_t i=0;i<count_;++i) {
            const auto& c=clusters[i];
            if(c.id!=snapshot.obstacles[i].id || c.indices.size()!=c.pointCount) {
                valid_=false; return false;
            }
            auto& surface=surfaces_[i];
            const std::size_t n=std::min(c.indices.size(),MotionSurface::capacity);
            for(std::size_t j=0;j<n;++j) {
                const auto index=c.indices[j*c.indices.size()/n];
                if(index<0 || static_cast<std::size_t>(index)>=cloud.points.size()) {
                    valid_=false; return false;
                }
                const auto& p=cloud.points[static_cast<std::size_t>(index)];
                const auto& R=pose.rotation;
                const ObstaclePoint3D world{
                    pose.position[0]+R[0]*p.x+R[1]*p.y+R[2]*p.z,
                    pose.position[1]+R[3]*p.x+R[4]*p.y+R[5]*p.z,
                    pose.position[2]+R[6]*p.x+R[7]*p.y+R[8]*p.z};
                if(!world.isFinite()) { valid_=false; return false; }
                surface.points[surface.count++]=world;
            }
        }
        return true;
    }
    bool matches(const WorldObstacleSnapshot& scan) const noexcept {
        return valid_ && sequence_==scan.scanSequence && count_==scan.obstacleCount &&
            std::abs(timestamp_-scan.timestamp)<=1e-9;
    }
    const MotionSurface& surface(std::size_t i) const noexcept { return surfaces_[i]; }
    // Used by deterministic tests and by no external source of velocity.
    MotionSurface& surface(std::size_t i) noexcept { return surfaces_[i]; }

    static MotionSurfaceAssessment assess(const MotionSurface& old,
            const MotionSurface& current,double dx,double dy) noexcept {
        MotionSurfaceAssessment result{};
        const double displacement=std::hypot(dx,dy);
        if(old.count<8 || current.count<8 || old.count>old.points.size() ||
           current.count>current.points.size() || !std::isfinite(displacement) ||
           displacement<0.25) return result;

        // A patch sliding along an observed planar surface is not observable
        // as rigid-object motion. Require transverse shape support or motion
        // normal to the surface, not merely shifting bounds along a rail.
        if(tangentialAmbiguity(old,dx,dy) || tangentialAmbiguity(current,dx,dy))
            return result;

        const double beforeA=nearestRms(old,current,0,0);
        const double beforeB=nearestRms(current,old,0,0);
        const double afterA=nearestRms(old,current,dx,dy);
        const double afterB=nearestRms(current,old,-dx,-dy);
        result.stationaryError=std::max(beforeA,beforeB);
        result.translatedError=std::max(afterA,afterB);
        // Actual translation must explain both point sets better than a
        // stationary hypothesis. A one-sided partial view is not sufficient.
        result.supported=std::isfinite(result.translatedError) &&
            beforeA-afterA>=0.07 && beforeB-afterB>=0.07 &&
            afterA<=0.20 && afterB<=0.20 &&
            afterA<=0.7*beforeA && afterB<=0.7*beforeB;
        return result;
    }
private:
    static double nearestRms(const MotionSurface& a,const MotionSurface& b,
                             double dx,double dy) noexcept {
        double sum=0;
        for(std::size_t i=0;i<a.count;++i) {
            const auto& p=a.points[i];
            double nearest=std::numeric_limits<double>::infinity();
            for(std::size_t j=0;j<b.count;++j) {
                const auto& q=b.points[j];
                const double x=p.x+dx-q.x,y=p.y+dy-q.y,z=p.z-q.z;
                nearest=std::min(nearest,x*x+y*y+z*z);
            }
            sum+=nearest;
        }
        return std::sqrt(sum/a.count);
    }
    static bool tangentialAmbiguity(const MotionSurface& surface,double dx,double dy) noexcept {
        const double len=std::hypot(dx,dy), ux=dx/len,uy=dy/len;
        double mx=0,my=0;
        for(std::size_t i=0;i<surface.count;++i) {
            mx+=surface.points[i].x;my+=surface.points[i].y;
        }
        mx/=surface.count;my/=surface.count;
        double along=0,across=0;
        for(std::size_t i=0;i<surface.count;++i) {
            const double x=surface.points[i].x-mx,y=surface.points[i].y-my;
            along+=std::pow(x*ux+y*uy,2);
            across+=std::pow(-x*uy+y*ux,2);
        }
        return along>1e-6 && across<0.04*along;
    }
    std::array<MotionSurface,WorldObstacleSnapshot::kMaxObstacles> surfaces_{};
    std::size_t count_=0;
    std::uint64_t sequence_=0;
    double timestamp_=0;
    bool valid_=false;
};
}
