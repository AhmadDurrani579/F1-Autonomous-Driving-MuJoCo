#pragma once
#include "SensorTypes.h"
#include "../geometry/TrackCorridorPrior.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace f1 {
// Simulation-only finite set of actual rays to the flat road's box-body height.
// This is sampled evidence, not continuous occupancy or ground-truth feedback.
class ExactForwardCorridorProbe {
public:
    static constexpr std::size_t kMaxRays=635;
    template<class Number> struct Pattern {
        std::array<Number,kMaxRays*3> directions{};
        std::array<double,kMaxRays> required{};
        std::array<double,kMaxRays> stations{};
        std::size_t count=0;
        bool routeAligned=false;
    };
    template<class Number> static Pattern<Number> pattern(const LiDARScanPose& pose,double maxRange) noexcept {
        Pattern<Number> p{};
        if(!pose.valid || !std::isfinite(maxRange) || maxRange<10) return p;
        for(double x:pose.position) if(!std::isfinite(x))return p;
        for(double x:pose.rotation) if(!std::isfinite(x))return p;
        if(pose.position[2]<.1 || pose.position[2]>3 || std::hypot(pose.rotation[0],pose.rotation[3])<.9)return p;
        const double h=std::atan2(pose.rotation[3],pose.rotation[0]);
        const double c=std::cos(h),s=std::sin(h);
        for(double d=6;d<=std::min(258.0,maxRange-2.0);d+=2){
            for(double y:{-1.4,-.7,0.0,.7,1.4}){
                const double xw=c*d-s*y,yw=s*d+c*y,zw=.5-pose.position[2];
                const double r=std::sqrt(xw*xw+yw*yw+zw*zw);
                if(p.count>=kMaxRays || !std::isfinite(r) || r+.25>maxRange)return Pattern<Number>{};
                const auto i=p.count++;
                p.directions[3*i]=static_cast<Number>(xw/r);
                p.directions[3*i+1]=static_cast<Number>(yw/r);
                p.directions[3*i+2]=static_cast<Number>(zw/r);
                p.required[i]=r+.25;p.stations[i]=d;
            }
        }
        return p;
    }
    template<class Number> static Pattern<Number> routePattern(
        const LiDARScanPose& pose,double maxRange,const TrackCorridorPrior& map) noexcept {
        Pattern<Number> p{};
        if(!pose.valid || !std::isfinite(maxRange) || maxRange<10)return p;
        for(double x:pose.position)if(!std::isfinite(x))return p;
        for(double x:pose.rotation)if(!std::isfinite(x))return p;
        if(pose.position[2]<.1 || pose.position[2]>3 ||
           std::hypot(pose.rotation[0],pose.rotation[3])<.9)return p;
        const double h=std::atan2(pose.rotation[3],pose.rotation[0]);
        const auto path=map.forwardPath(pose.position[0],pose.position[1],h,
                                        std::min(258.0,maxRange-2.0));
        const double prefix=TrackCorridorPrior::gentlePathPrefix(path);
        p.routeAligned=true;
        std::size_t j=1;
        for(double d=6;d<=prefix && j<path.count;d+=2){
            while(j+1<path.count && path.poses[j].distance<d)++j;
            const auto& a=path.poses[j-1];const auto& b=path.poses[j];
            const double u=(d-a.distance)/(b.distance-a.distance);
            const double hd=a.heading+u*std::remainder(b.heading-a.heading,6.283185307179586);
            const double x=a.x+u*(b.x-a.x), y=a.y+u*(b.y-a.y);
            for(double lateral:{-1.4,-.7,0.0,.7,1.4}){
                const double dx=x-std::sin(hd)*lateral-pose.position[0];
                const double dy=y+std::cos(hd)*lateral-pose.position[1];
                const double dz=.5-pose.position[2];
                const double r=std::sqrt(dx*dx+dy*dy+dz*dz);
                if(p.count>=kMaxRays||!std::isfinite(r)||r<=0||r+.25>maxRange)
                    return Pattern<Number>{};
                const auto i=p.count++;
                p.directions[3*i]=static_cast<Number>(dx/r);
                p.directions[3*i+1]=static_cast<Number>(dy/r);
                p.directions[3*i+2]=static_cast<Number>(dz/r);
                p.required[i]=r+.25;p.stations[i]=d;
            }
        }
        return p;
    }
    template<class Number> static CorridorProbeEvidence evaluate(const Pattern<Number>& p,
        const std::array<Number,kMaxRays>& distances,const std::array<int,kMaxRays>& ids,
        std::size_t geomCount) noexcept {
        CorridorProbeEvidence out{};out.requested=true;out.stop=CorridorProbeStop::Invalid;
        if(!p.count || p.count>kMaxRays || p.count%5 || !geomCount)return out;
        out.valid=true;out.routeAligned=p.routeAligned;
        for(std::size_t i=0;i<p.count;++i){
            const double r=distances[i];const int id=ids[i];
            const bool noHit=r==-1.0 && id==-1;
            // A finite, identified intersection beyond this probe endpoint is
            // not an intersection on the measured segment. Unknown/malformed
            // returns are never promoted to clear evidence.
            const bool hit=std::isfinite(r) && r>=0 && id>=0 && static_cast<std::size_t>(id)<geomCount;
            if((!noHit&&!hit) || (hit && r<p.required[i])){
                out.stop=hit?CorridorProbeStop::Hit:CorridorProbeStop::Invalid;
                out.blockedStation=p.stations[i];out.returnDistance=r;out.returnGeom=id;
                return out;
            }
            if(i%5==4)out.distance=std::max(0.0,p.stations[i]-2.85);
        }
        out.stop=CorridorProbeStop::RangeEnd;return out;
    }
};
}
