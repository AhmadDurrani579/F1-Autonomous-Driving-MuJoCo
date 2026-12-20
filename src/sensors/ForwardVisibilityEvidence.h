#pragma once
#include "SensorTypes.h"
#include <algorithm>
#include <cmath>
#include <limits>

namespace f1 {
// Sampled visibility for the flat, static obstacle test. This is evidence
// along discrete rays at box-body height, not continuous free-space proof.
struct ForwardVisibilityEvidence {
    double timestamp=0, distance=0;
    std::uint64_t sequence=0;
    bool valid=false;
    bool routeAligned=false;
    static ForwardVisibilityEvidence build(const LiDARData& data,const LiDARScanPose& pose,
                                               std::uint64_t sequence,bool preferExact=true) noexcept {
        ForwardVisibilityEvidence out{};
        if(!data.valid||!data.forwardValid||!pose.valid||!sequence||
           !std::isfinite(data.timestamp)||!std::isfinite(pose.timestamp)||std::abs(data.timestamp-pose.timestamp)>1e-9||
           data.forwardRayCount!=512u*32u||
           data.forwardRanges.size()!=data.forwardRayCount||
           data.forwardRayStatuses.size()!=data.forwardRayCount||
           !std::isfinite(data.forwardMaxRange)||data.forwardMaxRange<10)return out;
        for(double v:pose.rotation)if(!std::isfinite(v))return out;
        for(double v:pose.position)if(!std::isfinite(v))return out;
        if(preferExact && data.corridorProbe.requested){
            const auto& probe=data.corridorProbe;
            if(!probe.valid || !std::isfinite(probe.distance) || probe.distance<0 ||
               probe.distance>std::min(258.0,data.forwardMaxRange-2.0)-2.85)return out;
            out.timestamp=data.timestamp;out.sequence=sequence;out.valid=true;
            out.distance=probe.distance;out.routeAligned=probe.routeAligned;return out;
        }
        const auto& R=pose.rotation;
        const double heading=std::atan2(R[3],R[0]),c=std::cos(heading),s=std::sin(heading);
        constexpr double rad=3.14159265358979323846/180.0;
        out.timestamp=data.timestamp;out.sequence=sequence;out.valid=true;
        // Samples span the vehicle's 2.4m envelope at 0.5m above flat road.
        // At 200m ray angular quantization is ~0.34m vertical and ~0.21m
        // horizontal; at greater range enforce the same actual-ray bounds.
        // Never extrapolate beyond an observed ray or the configured range.
        for(double d=6;d<=std::min(258.0,data.forwardMaxRange-2.0);d+=2){
            bool clear=true;
            for(double lateral:{-1.4,-.7,0.0,.7,1.4}){
                const double dx=c*d-s*lateral,dy=s*d+c*lateral,dz=.5-pose.position[2];
                const double x=R[0]*dx+R[3]*dy+R[6]*dz;
                const double y=R[1]*dx+R[4]*dy+R[7]*dz;
                const double z=R[2]*dx+R[5]*dy+R[8]*dz;
                const double az=std::atan2(y,x)/rad,el=std::atan2(z,std::hypot(x,y))/rad;
                const long col=std::lround((az+30.0)/(60.0/512));
                const long ring=std::lround((el+3.0)/(6.0/31));
                if(col<0||col>=512||ring<0||ring>=32){clear=false;break;}
                const double a=(-30.0+col*(60.0/512))*rad,e=(-3.0+ring*(6.0/31))*rad;
                const double lx=std::cos(e)*std::cos(a),ly=std::cos(e)*std::sin(a),lz=std::sin(e);
                const double range=std::sqrt(x*x+y*y+z*z);
                const double wx=(R[0]*lx+R[1]*ly+R[2]*lz)*range;
                const double wy=(R[3]*lx+R[4]*ly+R[5]*lz)*range;
                const double wz=pose.position[2]+(R[6]*lx+R[7]*ly+R[8]*lz)*range;
                if(wz<.10||wz>.90||std::abs(-s*wx+c*wy-lateral)>.35||range+.25>data.forwardMaxRange){clear=false;break;}
                const auto index=static_cast<std::size_t>(ring*512+col);
                const auto status=data.forwardRayStatuses[index];
                if(status==LiDARRayStatus::NoHit)continue;
                if(status!=LiDARRayStatus::ValidHit||!std::isfinite(data.forwardRanges[index])||
                   data.forwardRanges[index]<range+.25){clear=false;break;}
            }
            if(!clear)break;
            out.distance=std::max(0.0,d-2.85); // sensor/front reserve
        }
        return out;
    }
    double remaining(double now,double speed,std::uint64_t scan) const noexcept {
        const double age=now-timestamp;
        if(!valid||sequence!=scan||!std::isfinite(age)||age<0||age>.15||!std::isfinite(speed))return 0;
        return std::max(0.0,distance-(std::max(0.0,speed)+4.0*age)*age);
    }
};
}
