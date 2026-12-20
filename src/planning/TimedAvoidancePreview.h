#pragma once
#include "LocalAvoidancePathUtils.h"
#include "../geometry/PersistentRoadMotionTracker.h"
#include "../geometry/MPCFootprintPrediction.h"
#include "../geometry/ConvexPolygonCollision.h"

namespace f1 {
// Shadow-only physical-time forecast. These are explicit assumed bounds
// for the crossing simulation, not validated dynamics for arbitrary actors.
struct TimedAvoidancePreview {
    enum class Status { Unknown, NoModeledConflict, PossibleConflict, UncertainConflict };
    struct Result {
        Status status=Status::Unknown;
        double horizon=0,remaining=0,firstLower=0,firstUpper=0;
        std::uint64_t trackId=0;
        std::size_t checked=0;
        bool pathComplete=false;
    };
    static const char* name(Status s) noexcept {
        switch(s){
            case Status::NoModeledConflict:return "NO_MODELED_CONFLICT";
            case Status::PossibleConflict:return "POSSIBLE_CONFLICT";
            case Status::UncertainConflict:return "UNCERTAIN_CONFLICT";
            default:return "UNKNOWN";
        }
    }
    static MPCPredictionSnapshot parameterize(const LocalAvoidanceTrajectory& path,
        double progress,double vx,double passSpeed,double now,bool& complete) noexcept {
        MPCPredictionSnapshot p{};complete=false;
        if(!path.valid || path.pointCount<2 || path.pointCount>path.points.size() ||
           !std::isfinite(path.pathLength) || !std::isfinite(progress) ||
           progress<0 || progress>=path.pathLength ||
           !std::isfinite(vx) || vx<0 || vx>16 ||
           !std::isfinite(passSpeed) || passSpeed<.5 || passSpeed>15 ||
           !std::isfinite(now))return p;
        p.timestamp=now;p.sequence=1;p.dt=.2;p.valid=true;
        double s=progress,speed=vx;
        for(std::size_t i=0;i<p.states.size();++i){
            const auto pt=sampleAvoidancePath(path,s);
            auto& state=p.states[i];state.time=i*p.dt;
            state.x=pt.x;state.y=pt.y;state.heading=pt.heading;state.vx=speed;
            ++p.stateCount;
            if(s>=path.pathLength-1e-9){complete=true;break;}
            const double next=std::clamp(passSpeed,std::max(0.0,speed-2*p.dt),speed+1*p.dt);
            s=std::min(path.pathLength,s+.5*(speed+next)*p.dt);speed=next;
        }
        return p;
    }
    static Result evaluate(const LocalAvoidanceTrajectory& path,double progress,double vx,
                           double passSpeed,double now,const PersistentRoadMotionTracker& tracker) noexcept {
        Result r{};
        if(!tracker.fresh(now))return r;
        auto p=parameterize(path,progress,vx,passSpeed,now,r.pathComplete);
        if(!p.valid)return r;
        MPCFootprintPrediction occupancy;
        if(!occupancy.build(p,now))return r;
        r.horizon=p.states[p.stateCount-1].time;
        r.remaining=path.pathLength-progress;
        // Unknown if the modeled route is truncated or a previously
        // confirmed track expired. Even a complete no-conflict result is
        // NOT a free-space certificate: unobserved actors are possible.
        r.status=r.pathComplete && !tracker.recentLoss(now)
            ?Status::NoModeledConflict:Status::Unknown;
        for(std::size_t i=0;i<occupancy.segmentCount;++i){
            const auto& s=occupancy.segments[i];
            for(std::size_t j=0;j<tracker.count();++j){
                const auto& t=tracker.track(j);
                const double a=now+s.startTime-t.timestamp,b=now+s.endTime-t.timestamp;
                if(a< -1e-9 || b<a || !std::isfinite(a+b))return Result{};
                const bool unknown=t.state==PersistentRoadMotionTracker::State::Tentative ||
                    (t.state==PersistentRoadMotionTracker::State::Coasting &&
                     now-t.timestamp>PersistentRoadMotionTracker::maxCoast);
                const double vx=unknown?0:t.vx,vy=unknown?0:t.vy;
                // Unknown crossing actors: 2.5 m/s assumed speed bound.
                // Confirmed motion: 0.5 m/s velocity and 1 m/s^2
                // acceleration uncertainty in addition to measurement error.
                const double m=t.uncertainty+(unknown?2.5*b:.5*b+.5*b*b);
                const std::array<FootprintPoint,4> box{{
                    {t.minX+std::min(vx*a,vx*b)-m,t.minY+std::min(vy*a,vy*b)-m},
                    {t.maxX+std::max(vx*a,vx*b)+m,t.minY+std::min(vy*a,vy*b)-m},
                    {t.maxX+std::max(vx*a,vx*b)+m,t.maxY+std::max(vy*a,vy*b)+m},
                    {t.minX+std::min(vx*a,vx*b)-m,t.maxY+std::max(vy*a,vy*b)+m}}};
                ++r.checked;
                const auto test=ConvexPolygonCollision::check(s.vertices,s.vertexCount,box,box.size());
                if(!test.isValid())return Result{};
                if(test.intersects()){
                    r.status=unknown || t.state==PersistentRoadMotionTracker::State::Coasting
                        ?Status::UncertainConflict:Status::PossibleConflict;
                    r.firstLower=s.startTime;r.firstUpper=s.endTime;r.trackId=t.id;
                    return r;
                }
            }
        }
        return r;
    }
};
}
