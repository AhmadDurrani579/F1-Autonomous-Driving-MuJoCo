#pragma once

// Experimental visual-only estimate. Two points in a YOLO box do not
// identify an object; never use these estimates for control or safety.
#include "CameraLiDARAssociation.h"
#include <array>
#include <cmath>
#include <cstddef>

namespace f1::fusion {
struct SignPointEstimate {
    Point3 position{};
    double distance = 0;
    double confidence = 0;
    std::size_t support = 0;
    // YOLO image rectangle projected onto a plane at the estimated depth.
    // It is an approximation, not a measured 3D object boundary.
    std::array<Point3, 4> outline{};
};

inline bool estimateSignFromPoints(const CameraFrame& camera,
    const DetectionFrame& frame, const ClusterFrame& scan,
    const Detection& detection, double nowSim, SignPointEstimate& out) {
    const Options options{};
    if (!validCamera(camera) || !std::isfinite(nowSim) ||
        !std::isfinite(frame.timestamp) || !std::isfinite(scan.timestamp) ||
        nowSim<0 || frame.timestamp<0 || scan.timestamp<0 || camera.sequence==0 ||
        frame.generation != camera.generation || scan.generation != camera.generation ||
        frame.sequence != camera.sequence ||
        std::abs(frame.timestamp-camera.timestamp)>1e-6 ||
        nowSim < camera.timestamp-1e-6 || nowSim < scan.timestamp-1e-6 ||
        nowSim-camera.timestamp>0.35 || nowSim-scan.timestamp>0.35 ||
        std::abs(camera.timestamp-scan.timestamp)>options.maxSensorSkew ||
        detection.classId!=1 || !std::isfinite(detection.confidence) ||
        detection.confidence<0.35 || detection.confidence>1 || !validRect(detection.bounds) ||
        scan.diagnosticProcessedPoints.size()>65536) return false;
    const double ty=std::tan(camera.verticalFovDeg*3.14159265358979323846/360.0);
    const double tx=ty*static_cast<double>(camera.width)/camera.height;
    if (!std::isfinite(tx) || !std::isfinite(ty) || tx<=0 || ty<=0) return false;
    std::array<Point3,128> p{};std::size_t n=0;
    const auto& r=camera.cameraToWorld; const auto& b=detection.bounds;
    for (const auto& q: scan.diagnosticProcessedPoints) {
        if (!finitePoint(q)) continue;
        const double dx=q.x-camera.position.x,dy=q.y-camera.position.y,dz=q.z-camera.position.z;
        const double depth=-(r[2]*dx+r[5]*dy+r[8]*dz);
        if (!std::isfinite(depth) || depth<2.0 || depth>80.0) continue;
        const double u=0.5+(r[0]*dx+r[3]*dy+r[6]*dz)/(2*depth*tx);
        const double v=0.5-(r[1]*dx+r[4]*dy+r[7]*dz)/(2*depth*ty);
        if (!std::isfinite(u)||!std::isfinite(v)||u<b.left||u>b.right||v<b.top||v>b.bottom) continue;
        if (n==p.size()) return false; // Do not silently discard ambiguity.
        p[n++]=q;
    }
    if (n<2) return false;
    std::array<std::size_t,128> parent{};
    for(std::size_t i=0;i<n;++i)parent[i]=i;
    auto root=[&](std::size_t x){while(parent[x]!=x)x=parent[x];return x;};
    for(std::size_t i=0;i<n;++i)for(std::size_t j=i+1;j<n;++j){
        const double dx=p[i].x-p[j].x,dy=p[i].y-p[j].y,dz=p[i].z-p[j].z;
        if(dx*dx+dy*dy+dz*dz<=0.64){auto a=root(i),b2=root(j);if(a!=b2)parent[a]=b2;}
    }
    std::array<std::size_t,128> counts{};
    for(std::size_t i=0;i<n;++i)++counts[root(i)];
    std::size_t selected=n,groups=0;
    for(std::size_t i=0;i<n;++i)if(counts[i]>=2){selected=i;++groups;}
    if(groups!=1) return false; // Ambiguous depth/position evidence.
    double minx=1e100,miny=1e100,minz=1e100,maxx=-1e100,maxy=-1e100,maxz=-1e100;
    Point3 centre{};
    for(std::size_t i=0;i<n;++i)if(root(i)==selected){
        minx=std::min(minx,p[i].x);maxx=std::max(maxx,p[i].x);
        miny=std::min(miny,p[i].y);maxy=std::max(maxy,p[i].y);
        minz=std::min(minz,p[i].z);maxz=std::max(maxz,p[i].z);
        centre.x+=p[i].x;centre.y+=p[i].y;centre.z+=p[i].z;
    }
    if(maxx-minx>2 || maxy-miny>2 || maxz-minz>2 || maxz-minz<0.12) return false;
    const double count=static_cast<double>(counts[selected]);centre.x/=count;centre.y/=count;centre.z/=count;
    const double dx=centre.x-camera.position.x,dy=centre.y-camera.position.y,dz=centre.z-camera.position.z;
    const double distance=std::sqrt(dx*dx+dy*dy+dz*dz);
    if(!finitePoint(centre)||!std::isfinite(distance)) return false;
    // A camera-facing plane at the supporting points' mean depth gives a
    // visual outline. Sign orientation and physical size remain unmeasured.
    const double planeDepth=-(r[2]*dx+r[5]*dy+r[8]*dz);
    const double width=2*planeDepth*tx*(b.right-b.left);
    const double height=2*planeDepth*ty*(b.bottom-b.top);
    if(!std::isfinite(planeDepth)||planeDepth<2.0||planeDepth>80.0||
       !std::isfinite(width)||!std::isfinite(height)||
       width<0.01||height<0.01||width>6.0||height>6.0) return false;
    const auto toWorld=[&](double u,double v) {
        const double x=(2*u-1)*planeDepth*tx;
        const double y=(1-2*v)*planeDepth*ty;
        const double z=-planeDepth;
        return Point3{camera.position.x+r[0]*x+r[1]*y+r[2]*z,
                      camera.position.y+r[3]*x+r[4]*y+r[5]*z,
                      camera.position.z+r[6]*x+r[7]*y+r[8]*z};
    };
    const std::array<Point3,4> outline{
        toWorld(b.left,b.top),toWorld(b.right,b.top),
        toWorld(b.right,b.bottom),toWorld(b.left,b.bottom)};
    for(const auto& corner:outline) if(!finitePoint(corner)) return false;
    out={centre,distance,detection.confidence,counts[selected],outline};return true;
}
} // namespace f1::fusion
