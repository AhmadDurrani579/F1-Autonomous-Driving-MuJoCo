#include "planning/TimedAvoidancePreview.h"
#include "geometry/TrackCorridorPrior.h"
#include <cassert>
#include <cstdio>
#include <memory>
#include <sstream>
using namespace f1;
static LocalAvoidanceTrajectory straight(double length){
    LocalAvoidanceTrajectory p{};p.valid=true;p.pointCount=2;p.pathLength=length;
    p.points[1].x=length;p.points[1].arcLength=length;
    return p;
}
int main(){
    TrackCorridorPrior map;
    std::stringstream csv;
    csv<<"s_m,x_m,y_m,z_m,heading_rad,curvature_radpm,width_right_m,width_left_m\n";
    for(int i=0;i<=400;++i)csv<<i<<","<<i<<",0,0,0,0,6,6\n";
    assert(map.load(csv));
    auto scan=std::make_unique<WorldObstacleSnapshot>();
    auto road=std::make_unique<WorldCorridorSnapshot>();
    auto evidence=std::make_unique<MotionSurfaceEvidence>();
    auto tracker=std::make_unique<PersistentRoadMotionTracker>();
    auto frame=[&](double t,std::uint64_t seq,double x,double y,bool sparse=false,bool present=true,bool complete=true){
        scan->clear();scan->valid=true;scan->complete=true;
        scan->timestamp=t;scan->scanSequence=seq;
        ObstacleScanPose pose{};pose.valid=true;pose.sequence=seq;pose.timestamp=t;
        if(present){
            LocalObstacleBounds b{};b.id=static_cast<std::uint32_t>(seq);
            b.pointCount=sparse?5:24;
            b.minimum={x-(sparse?.025:.5),y-(sparse?.025:.5),.1};
            b.maximum={x+(sparse?.025:.5),y+(sparse?.025:.5),.9};
            scan->obstacles[0]=WorldObstacleGenerator{}.generate(b,pose,t,seq);
            scan->obstacleCount=scan->inputClusterCount=1;
        }
        // Build map with enough rear coverage; road extends across x=30.
        assert(map.build(20,0,t,seq,*road,160));
        assert(evidence->buildMetadata(*scan,pose));
        if(present){
            auto& sf=evidence->surface(0);
            if(sparse){
                for(int j=0;j<5;++j)sf.points[sf.count++]={x,y,.1+.2*j};
            }else{
                // Two visible faces; ground-independent surface confirmation.
                for(int i=0;i<4;++i)for(int j=0;j<3;++j){
                    sf.points[sf.count++]={x-.5,y-.5+i/3.0,.1+j*.4};
                    sf.points[sf.count++]={x-.5+i/3.0,y-.5,.1+j*.4};
                }
            }
        }
        scan->complete=complete;
        return tracker->update(*scan,*road,*evidence);
    };
    assert(frame(1,1,30,-2.5));
    assert(tracker->count()==1 && tracker->track(0).state==PersistentRoadMotionTracker::State::Tentative);
    auto id=tracker->track(0).id;
    assert(frame(1.3,2,30,-2.05));
    assert(tracker->track(0).id==id && tracker->track(0).confirmations==1);
    assert(frame(1.6,3,30,-1.6));
    assert(tracker->track(0).state==PersistentRoadMotionTracker::State::Moving);
    assert(std::abs(tracker->track(0).vy-1.5)<1e-8 && tracker->track(0).id==id);
    std::puts("PASS: rigid measured-surface motion, stable identity and velocity");
    auto result=TimedAvoidancePreview::evaluate(straight(50),0,6.667,6.667,1.6,*tracker);
    assert(result.status==TimedAvoidancePreview::Status::PossibleConflict);
    assert(result.firstLower>1.5 && result.pathComplete && result.trackId==id);
    std::printf("PASS: time-dependent collision beyond old 1.5s preview [%.2f,%.2f]s horizon %.2fs\n",
        result.firstLower,result.firstUpper,result.horizon);

    // Five-point vertical edge from same moving obstacle. Do not overwrite
    // confirmed velocity or shrink the last dense footprint to a thin strip.
    assert(frame(1.65,4,30.5,-1.525,true));
    const auto& sparse=tracker->track(0);
    assert(tracker->count()==1 && sparse.id==id &&
           sparse.state==PersistentRoadMotionTracker::State::Coasting);
    assert(std::abs(sparse.vy-1.5)<1e-8 && sparse.maxX-sparse.minX>.9);
    assert(frame(1.8,5,0,0,false,false));
    assert(tracker->count()==1 && tracker->track(0).id==id);
    result=TimedAvoidancePreview::evaluate(straight(50),0,6.667,6.667,1.8,*tracker);
    assert(result.status==TimedAvoidancePreview::Status::UncertainConflict);
    std::puts("PASS: sparse five-point return and brief occlusion preserve motion as uncertain occupancy");
    assert(frame(3.3,6,0,0,false,false));
    assert(tracker->count()==0 && tracker->expired()==1);
    assert(TimedAvoidancePreview::evaluate(straight(50),0,6.667,6.667,3.3,*tracker).status==
           TimedAvoidancePreview::Status::Unknown);
    std::puts("PASS: expired previously moving track is not reported as clear");
    assert(frame(3.4,7,30,7)); // off mapped road, no motion inference
    assert(tracker->count()==0);
    assert(TimedAvoidancePreview::evaluate(straight(20),0,10,6.667,3.4,*tracker).status==
           TimedAvoidancePreview::Status::Unknown);
    assert(frame(5.0,8,0,0,false,false));
    auto clear=TimedAvoidancePreview::evaluate(straight(20),0,10,6.667,5.0,*tracker);
    assert(clear.status==TimedAvoidancePreview::Status::NoModeledConflict && clear.pathComplete);
    assert(TimedAvoidancePreview::evaluate(straight(200),0,2,2,5.0,*tracker).status==
           TimedAvoidancePreview::Status::Unknown);
    assert(TimedAvoidancePreview::evaluate(straight(20),0,10,6.667,5.2,*tracker).status==
           TimedAvoidancePreview::Status::Unknown);
    assert(!frame(5.1,9,20,0,false,true,false));
    assert(!tracker->fresh(5.1));
    std::puts("PASS: off-road motion gate, empty model semantics, stale scan, incomplete scan and truncated horizon");
    bool complete=false;
    const auto profile=TimedAvoidancePreview::parameterize(straight(50),0,10,6.667,1,complete);
    assert(complete && profile.stateCount>20 && profile.states.front().vx==10);
    assert(profile.states[1].vx<10 && profile.states[1].vx>6.667);
    for(std::size_t i=1;i<profile.stateCount;++i)
        assert(profile.states[i].time>profile.states[i-1].time &&
               profile.states[i].x>=profile.states[i-1].x &&
               profile.states[i].x<=50+1e-9);
    std::puts("PASS: physical-time speed ramp and bounded endpoint sampling");
    tracker->reset();
    assert(frame(6,10,30.45,-2.5,true));
    const auto sparseId=tracker->track(0).id;
    assert(frame(6.3,11,30,-2.05));
    assert(tracker->track(0).id==sparseId && tracker->track(0).state==
           PersistentRoadMotionTracker::State::Tentative);
    assert(frame(6.6,12,30,-1.6));
    assert(frame(6.9,13,30,-1.15));
    assert(tracker->track(0).id==sparseId && tracker->track(0).state==
           PersistentRoadMotionTracker::State::Moving);
    std::puts("PASS: tentative sparse track survives densification and subsequent motion confirmation");
    tracker->reset();scan->clear();
    scan->valid=scan->complete=true;scan->timestamp=8;scan->scanSequence=20;
    ObstacleScanPose overloadPose{};overloadPose.valid=true;
    overloadPose.timestamp=8;overloadPose.sequence=20;
    for(std::size_t i=0;i<=PersistentRoadMotionTracker::capacity;++i){
        LocalObstacleBounds b{};b.id=static_cast<std::uint32_t>(i);b.pointCount=5;
        const double x=20+static_cast<double>(i%50)*.2;
        const double y=-2+static_cast<double>(i/50)*.5;
        b.minimum={x,y,.1};b.maximum={x+.1,y+.1,.9};
        scan->obstacles[i]=WorldObstacleGenerator{}.generate(b,overloadPose,8,20);
    }
    scan->obstacleCount=scan->inputClusterCount=PersistentRoadMotionTracker::capacity+1;
    assert(map.build(20,0,8,20,*road,160));
    assert(evidence->buildMetadata(*scan,overloadPose));
    assert(!tracker->update(*scan,*road,*evidence) && !tracker->fresh(8));
    std::puts("PASS: tracker capacity overflow remains unknown");
    std::puts("PHASE 69.1 SHADOW FOUNDATION VALIDATION PASSED");
}
