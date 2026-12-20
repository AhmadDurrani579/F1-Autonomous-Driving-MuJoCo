#pragma once
#include "MotionSurfaceEvidence.h"
#include "WorldCorridorSnapshot.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>

namespace f1 {
// Experimental LiDAR-only road-object history. Observed static occupancy is
// never removed. The map gates motion estimation, not collision geometry.
class PersistentRoadMotionTracker {
public:
    enum class State { Tentative, Moving, Coasting };
    struct Track {
        std::uint64_t id=0;
        double x=0,y=0,vx=0,vy=0;
        double minX=0,maxX=0,minY=0,maxY=0;
        double timestamp=0,lastSupport=0,anchorTime=0,anchorX=0,anchorY=0;
        double uncertainty=.35;
        unsigned confirmations=0;
        std::size_t points=0;
        State state=State::Tentative;
        MotionSurface anchor{};
    };
    static constexpr std::size_t capacity=256;
    static constexpr double maxCoast=0.75;
    static constexpr double maxHistory=1.5;
    static const char* name(State s) noexcept {
        switch(s) {
            case State::Moving:return "MOVING";
            case State::Coasting:return "COASTING";
            default:return "TENTATIVE";
        }
    }
    void reset() noexcept {
        count_=0;sequence_=0;time_=0;nextId_=0;valid_=false;expired_=0;lossUntil_=-1;
    }
    std::size_t count() const noexcept{return count_;}
    const Track& track(std::size_t i) const noexcept{return tracks_[i];}
    bool fresh(double now) const noexcept {
        return valid_ && std::isfinite(now) && now>=time_-1e-9 && now-time_<=.15;
    }
    std::uint64_t sequence() const noexcept{return sequence_;}
    std::size_t expired() const noexcept{return expired_;}
    bool recentLoss(double now) const noexcept{return now<=lossUntil_;}
    bool update(const WorldObstacleSnapshot& scan,const WorldCorridorSnapshot& map,
                const MotionSurfaceEvidence& evidence) noexcept {
        if(!scan.isCompleteAndFresh(scan.timestamp) ||
           scan.obstacleCount>scan.obstacles.size() || !map.complete ||
           !map.isFresh(scan.timestamp) || map.scanSequence!=scan.scanSequence ||
           std::abs(map.timestamp-scan.timestamp)>1e-9 || !evidence.matches(scan) ||
           map.vertexCount>map.vertices.size() || map.triangleCount>map.triangles.size() ||
           !map.triangleCount) {valid_=false;return false;}
        if(valid_ && sequence_==scan.scanSequence && time_==scan.timestamp)return true;
        if(sequence_ && (scan.scanSequence<=sequence_ || scan.timestamp<=time_))reset();
        for(std::size_t k=0;k<map.triangleCount;++k)
            for(auto j:map.triangles[k].indices)
                if(j>=map.vertexCount){valid_=false;return false;}
        constexpr auto none=std::numeric_limits<std::size_t>::max();
        std::array<std::size_t,WorldObstacleSnapshot::kMaxObstacles> matchOld{};
        std::array<std::size_t,capacity> matchNew{};
        std::array<double,WorldObstacleSnapshot::kMaxObstacles> oldCost{};
        std::array<double,capacity> newCost{};
        std::array<bool,WorldObstacleSnapshot::kMaxObstacles> eligible{};
        matchOld.fill(none);matchNew.fill(none);
        oldCost.fill(std::numeric_limits<double>::infinity());
        newCost.fill(std::numeric_limits<double>::infinity());
        for(std::size_t j=0;j<scan.obstacleCount;++j) {
            const auto& o=scan.obstacles[j];
            if(!o.valid || o.scanSequence!=scan.scanSequence ||
               o.timestamp!=scan.timestamp || !finiteBounds(o)){
                valid_=false;return false;
            }
            const double x=(o.minX+o.maxX)/2,y=(o.minY+o.maxY)/2;
            const double span=std::max(o.maxX-o.minX,o.maxY-o.minY);
            eligible[j]=!o.extendedFragment && o.pointCount>=5 && span<=7.0 &&
                o.maxZ-o.minZ>=.10 && o.maxZ-o.minZ<=4.0 && onRoad(x,y,map);
            if(!eligible[j])continue;
            for(std::size_t i=0;i<count_;++i) {
                const auto& p=tracks_[i];
                const double age=scan.timestamp-p.timestamp;
                const double supportAge=scan.timestamp-p.lastSupport;
                if(age<0 || supportAge>maxHistory || age>maxHistory)continue;
                const bool moving=p.state!=State::Tentative;
                const double dx=x-p.x-(moving?p.vx*age:0);
                const double dy=y-p.y-(moving?p.vy*age:0);
                const double dist=std::hypot(dx,dy);
                // Sparse edge returns can be inside the translated footprint
                // rather than near its centre. Genuine velocity updates below
                // still require dense surface agreement.
                const double gate=moving? .65+std::min(1.5,
                    .5*std::max(p.maxX-p.minX,p.maxY-p.minY))+2*supportAge
                    : .55+3*supportAge;
                if(dist>gate)continue;
                if(dist<oldCost[j]){oldCost[j]=dist;matchOld[j]=i;}
                if(dist<newCost[i]){newCost[i]=dist;matchNew[i]=j;}
            }
        }
        std::size_t used=0;
        expired_=0;
        for(std::size_t j=0;j<scan.obstacleCount;++j){
            if(!eligible[j])continue;
            if(used>=capacity){valid_=false;return false;}
            const auto& o=scan.obstacles[j];
            const auto& surface=evidence.surface(j);
            const bool dense=o.pointCount>=8 && surface.count>=8;
            const double x=(o.minX+o.maxX)/2,y=(o.minY+o.maxY)/2;
            Track t{};
            const auto i=matchOld[j];
            if(i!=none && matchNew[i]==j){
                t=tracks_[i];
                const bool previousMotion=t.state!=State::Tentative;
                const double dt=scan.timestamp-t.anchorTime;
                bool supported=false;
                if(dense && t.anchor.count>=8 && dt>=.25 && dt<=.9){
                    const double vx=(x-t.anchorX)/dt,vy=(y-t.anchorY)/dt;
                    const double speed=std::hypot(vx,vy);
                    const auto proof=MotionSurfaceEvidence::assess(t.anchor,surface,vx*dt,vy*dt);
                    if(speed>=.5 && speed<=12 && proof.supported){
                        const bool consistent=t.confirmations &&
                            std::hypot(vx-t.vx,vy-t.vy)<=std::max(.8,.4*speed);
                        t.confirmations=consistent?std::min(3u,t.confirmations+1):1u;
                        t.vx=consistent?.5*(vx+t.vx):vx;
                        t.vy=consistent?.5*(vy+t.vy):vy;
                        supported=true;
                    } else if(!previousMotion) {
                        t.confirmations=0;t.vx=t.vy=0;
                    }
                    t.anchor=surface;t.anchorTime=scan.timestamp;t.anchorX=x;t.anchorY=y;
                } else if(dense && (t.anchor.count<8 || dt>.9)) {
                    t.anchor=surface;t.anchorTime=scan.timestamp;t.anchorX=x;t.anchorY=y;
                    if(!previousMotion)t.confirmations=0;
                }
                if(supported && t.confirmations>=2){
                    const Track previous=t;
                    setObservation(t,o,scan.timestamp);t.state=State::Moving;
                    if(previousMotion){
                        const double dx=t.x-previous.x,dy=t.y-previous.y;
                        t.minX=std::min(t.minX,previous.minX+dx);
                        t.maxX=std::max(t.maxX,previous.maxX+dx);
                        t.minY=std::min(t.minY,previous.minY+dy);
                        t.maxY=std::max(t.maxY,previous.maxY+dy);
                    }
                    t.uncertainty=.35;
                } else if(supported && t.confirmations<2) {
                    // Direction change starts a fresh motion hypothesis;
                    // never coast a new velocity on the old position.
                    t.state=State::Tentative;
                    setObservation(t,o,scan.timestamp);t.uncertainty=.5;
                } else if(previousMotion && scan.timestamp-t.timestamp<=maxCoast){
                    // Do not overwrite centre/velocity with the centroid of
                    // a five-point edge fragment or a changed visible face.
                    t.state=State::Coasting;
                    // Include the observed fragment in the anchored box
                    // so a sparse edge cannot narrow the modeled occupancy.
                    const double age=scan.timestamp-t.timestamp;
                    t.minX=std::min(t.minX,o.minX-t.vx*age);
                    t.maxX=std::max(t.maxX,o.maxX-t.vx*age);
                    t.minY=std::min(t.minY,o.minY-t.vy*age);
                    t.maxY=std::max(t.maxY,o.maxY-t.vy*age);
                } else {
                    if(previousMotion){++expired_;t.confirmations=0;t.vx=t.vy=0;}
                    t.state=State::Tentative;
                    setObservation(t,o,scan.timestamp);t.uncertainty=.5;
                }
            }else{
                t.id=++nextId_;setObservation(t,o,scan.timestamp);
                if(dense){t.anchor=surface;t.anchorTime=scan.timestamp;t.anchorX=x;t.anchorY=y;}
            }
            t.lastSupport=scan.timestamp;t.points=o.pointCount;
            scratch_[used++]=t;
        }
        for(std::size_t i=0;i<count_;++i){
            const auto j=matchNew[i];
            if(j!=none && matchOld[j]==i)continue;
            auto p=tracks_[i];
            if(scan.timestamp-p.lastSupport>maxHistory ||
               scan.timestamp-p.timestamp>maxHistory){
                if(p.state!=State::Tentative)++expired_;
                continue;
            }
            if(p.state!=State::Tentative)p.state=State::Coasting;
            if(used>=capacity){valid_=false;return false;}
            scratch_[used++]=p;
        }
        if(expired_)lossUntil_=scan.timestamp+maxHistory;
        tracks_.swap(scratch_);count_=used;time_=scan.timestamp;
        sequence_=scan.scanSequence;valid_=true;return true;
    }
private:
    static bool finiteBounds(const WorldObstacleGeometry& o) noexcept{
        return std::isfinite(o.minX)&&std::isfinite(o.maxX)&&
            std::isfinite(o.minY)&&std::isfinite(o.maxY)&&
            std::isfinite(o.minZ)&&std::isfinite(o.maxZ)&&
            o.minX<=o.maxX&&o.minY<=o.maxY&&o.minZ<=o.maxZ;
    }
    static void setObservation(Track& t,const WorldObstacleGeometry& o,double now) noexcept {
        t.x=(o.minX+o.maxX)/2;t.y=(o.minY+o.maxY)/2;
        t.minX=o.minX;t.maxX=o.maxX;t.minY=o.minY;t.maxY=o.maxY;t.timestamp=now;
    }
    static bool onRoad(double x,double y,const WorldCorridorSnapshot& map) noexcept{
        for(std::size_t k=0;k<map.triangleCount;++k){
            const auto& tri=map.triangles[k];
            if(x<tri.minX || x>tri.maxX || y<tri.minY || y>tri.maxY)continue;
            const auto& a=map.vertices[tri.indices[0]];
            const auto& b=map.vertices[tri.indices[1]];
            const auto& c=map.vertices[tri.indices[2]];
            if(!std::isfinite(a.x+a.y+b.x+b.y+c.x+c.y) || tri.area<=0)continue;
            auto side=[&](const auto& p,const auto& q){return (q.x-p.x)*(y-p.y)-(q.y-p.y)*(x-p.x);};
            const double u=side(a,b),v=side(b,c),w=side(c,a);
            if((u>=-1e-9&&v>=-1e-9&&w>=-1e-9)||(u<=1e-9&&v<=1e-9&&w<=1e-9))return true;
        }
        return false;
    }
    std::array<Track,capacity> tracks_{},scratch_{};
    std::size_t count_=0,expired_=0;
    double time_=0,lossUntil_=-1;
    std::uint64_t sequence_=0,nextId_=0;
    bool valid_=false;
};
}
