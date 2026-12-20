#include "planning/AdaptiveCruisePolicy.h"
#include "sensors/ForwardVisibilityEvidence.h"
#include "sensors/ExactForwardCorridorProbe.h"
#include "sensors/ForwardLiDARPair.h"
#include "geometry/TrackCorridorPrior.h"
#include <cassert>
#include <cstdio>
#include <filesystem>
using namespace f1;
int main(){
    LiDARData d{};
    LiDARScanPose p{};d.valid=d.forwardValid=p.valid=true;d.timestamp=p.timestamp=1;
    p.position={0,0,.8};d.forwardRayCount=512*32;d.forwardMaxRange=200;
    d.forwardRanges.assign(d.forwardRayCount,-1);
    d.forwardRayStatuses.assign(d.forwardRayCount,LiDARRayStatus::NoHit);
    // Sensor worker must preserve the organized directional ray evidence.
    LiDARData surround{},forward{};
    surround.valid=forward.valid=true;surround.sequence=forward.sequence=1;
    surround.timestamp=forward.timestamp=1;
    forward.totalRays=512*32;forward.horizontalSamples=512;forward.verticalChannels=32;
    forward.ranges=d.forwardRanges;forward.rayStatuses=d.forwardRayStatuses;forward.rayMaximumRangeM=200;
    setenv("F1_ADAPTIVE_CRUISE","1",1);
    assert(ForwardLiDARPair::attach(surround,p,std::move(forward),p));
    assert(surround.forwardRayStatuses.size()==512*32&&surround.forwardRanges.size()==512*32);
    std::puts("PASS: synchronized forward-pair organized ray transfer");
    auto v=ForwardVisibilityEvidence::build(d,p,1);
    assert(v.valid&&v.distance>190);
    const auto cap=AdaptiveCruisePolicy::limit(30,15,v.distance,195);
    assert(cap>25&&cap<=30);
    const auto max=AdaptiveCruisePolicy::limit(40,15,v.distance,195);
    assert(max<40&&max>=cap-1e-6);
    std::printf("PASS: requested 30 cap %.3f, requested 40 cap %.3f at sampled range %.3f\n",cap,max,v.distance);
    assert(AdaptiveCruisePolicy::requiredRange(cap,15)<=v.distance+1e-5);
    for(int s=5;s<=40;++s)
        for(int r=0;r<=200;++r){
            const auto speed=AdaptiveCruisePolicy::limit(s,std::min(15.0,double(s)),r,r);
            assert(speed<=s&&speed>=std::min(15,s));
            if(speed>15)assert(AdaptiveCruisePolicy::requiredRange(speed,15)<=r+1e-5);
        }
    std::puts("PASS: all 5-40 m/s requests and 0-200 m range constraints");
    // Insert a hit in all elevations for the central few columns: observed
    // near-horizontal centre sector cannot claim free range beyond this hit.
    for(int row=0;row<32;++row)for(int col=254;col<=258;++col){
        const auto i=row*512+col;
        d.forwardRayStatuses[i]=LiDARRayStatus::ValidHit;d.forwardRanges[i]=100;
    }
    v=ForwardVisibilityEvidence::build(d,p,1);
    assert(v.valid&&v.distance<100);
    assert(AdaptiveCruisePolicy::limit(30,15,v.distance,195)==15);
    assert(AdaptiveCruisePolicy::limit(30,15,100,195)==15);
    std::puts("PASS: raw obstacle returns cap approach speed despite no PCL classification");
    assert(v.remaining(1.2,30,1)==0&&v.remaining(1.01,30,2)==0);
    d.forwardRayStatuses.clear();
    assert(!ForwardVisibilityEvidence::build(d,p,1).valid);
    assert(AdaptiveCruisePolicy::limit(30,15,0,195)==15);
    assert(AdaptiveCruisePolicy::limit(30,15,195,20)==15);
    std::puts("PASS: missing/stale rays and upcoming curve restrict cruise to baseline");
    TrackCorridorPrior map;
    const auto root=std::filesystem::path(__FILE__).parent_path().parent_path().parent_path();
    assert(map.loadFile((root/"tracks/monza/monza_centerline.csv").string()));
    const double first=map.straightPreviewDistance(-.320123,1.087714,1.47295358);
    const double curve=map.straightPreviewDistance(81.491620,895.479582,1.487969);
    assert(first>150&&curve<40);
    std::printf("PASS: Monza straight coverage %.3f m; curve approach %.3f m\n",first,curve);
    // Opt-in 260m virtual scan, no relaxation of the obstacle reserve.
    LiDARConfig cfg{};
    unsetenv("F1_ADAPTIVE_LONG_RANGE");
    assert(ForwardLiDARPair::profile(cfg).range.maxM==cfg.range.maxM);
    setenv("F1_ADAPTIVE_LONG_RANGE","1",1);
    assert(ForwardLiDARPair::profile(cfg).range.maxM==260);
    d.forwardMaxRange=260;
    d.forwardRanges.assign(d.forwardRayCount,-1);
    d.forwardRayStatuses.assign(d.forwardRayCount,LiDARRayStatus::NoHit);
    v=ForwardVisibilityEvidence::build(d,p,1);
    const double longStraight=map.straightPreviewDistance(-.320123,1.087714,1.47295358,258);
    const double required=AdaptiveCruisePolicy::requiredRange(30,15);
    std::printf("30m/s: required=%.3f sampled=%.3f straight=%.3f\n",required,v.distance,longStraight);
    assert(v.valid && v.distance>=required && longStraight>=required);
    assert(AdaptiveCruisePolicy::limit(30,15,v.distance,longStraight)>29.999);
    assert(AdaptiveCruisePolicy::limit(30,15,v.distance,40)==15);
    for(int row=0;row<32;++row) for(int col=254;col<=258;++col){
        const auto i=row*512+col;
        d.forwardRayStatuses[i]=LiDARRayStatus::ValidHit;d.forwardRanges[i]=180;
    }
    v=ForwardVisibilityEvidence::build(d,p,1);
    assert(v.distance<180 && AdaptiveCruisePolicy::limit(30,15,v.distance,longStraight)<30);
    assert(v.remaining(1.2,30,1)==0);
    std::puts("PASS: opt-in 30m/s admission on clear straight; obstruction, curve and stale scan restrict speed");
    // Probe directions use world yaw and exact endpoints, independent of
    // pitch-induced angular-grid quantization. No hit is inferred from PCL.
    using Probe=ExactForwardCorridorProbe;
    std::array<double,Probe::kMaxRays> hit{};hit.fill(-1);
    std::array<int,Probe::kMaxRays> id{};id.fill(-1);
    p.rotation={.99995,0,.01,0,1,0,-.01,0,.99995};
    auto pattern=Probe::pattern<double>(p,260);
    assert(pattern.count==635);
    for(std::size_t i=0;i<pattern.count;++i){
        const auto r=pattern.required[i]-.25;
        assert(std::abs(p.position[2]+r*pattern.directions[i*3+2]-.5)<1e-10);
    }
    d.corridorProbe=Probe::evaluate(pattern,hit,id,100);
    auto exact=ForwardVisibilityEvidence::build(d,p,1);
    assert(exact.valid && exact.distance>250);
    assert(AdaptiveCruisePolicy::limit(30,15,exact.distance,longStraight)>29.999);
    // Recorded pose at t=52.070, where the 260m trial remained at 14.982m/s.
    const double recordedStraight=map.straightPreviewDistance(53.361474,564.101024,1.486182,258);
    std::printf("Recorded post-pass pose: straight=%.3f exact=%.3f\n",recordedStraight,exact.distance);
    assert(recordedStraight>=required);
    assert(AdaptiveCruisePolicy::limit(30,15,exact.distance,recordedStraight)>29.999);
    // Any actual near hit at one of the tested lateral samples stops the prefix.
    hit[5*40+2]=pattern.required[5*40+2]-1;id[5*40+2]=1;
    d.corridorProbe=Probe::evaluate(pattern,hit,id,100);
    assert(d.corridorProbe.stop==CorridorProbeStop::Hit && d.corridorProbe.distance<86);
    assert(AdaptiveCruisePolicy::limit(30,15,d.corridorProbe.distance,longStraight)==15);
    // Mismatched sentinel is invalid, not clear.
    hit[0]=-1;id[0]=1;
    d.corridorProbe=Probe::evaluate(pattern,hit,id,100);
    assert(d.corridorProbe.stop==CorridorProbeStop::Invalid && d.corridorProbe.distance==0);
    d.corridorProbe.valid=false;
    assert(!ForwardVisibilityEvidence::build(d,p,1).valid);
    std::puts("PASS: exact samples retain target height with pitch; hits and invalid returns restrict the prefix");
    // Actual t=20.000 pose from the clear Monza 30m/s run:
    // the tangent drift, not physical obstruction, capped speed at 23m/s.
    const double x=33.418189,y=341.943032,h=1.473801;
    const double old=map.straightPreviewDistance(x,y,h,258);
    const double gentle=map.gentlePreviewDistance(x,y,h);
    p.position={x+.5*std::cos(h),y+.5*std::sin(h),.8};
    p.rotation={std::cos(h),-std::sin(h),0,std::sin(h),std::cos(h),0,0,0,1};
    auto routed=Probe::routePattern<double>(p,260,map);
    hit.fill(-1);id.fill(-1);
    d.corridorProbe=Probe::evaluate(routed,hit,id,100);
    exact=ForwardVisibilityEvidence::build(d,p,1);
    const double routedLimit=AdaptiveCruisePolicy::limit(30,15,exact.remaining(1.05,30,1),gentle);
    std::printf("Recorded dip: old=%.3f gentle=%.3f routed=%.3f limit=%.3f\n",old,gentle,exact.distance,routedLimit);
    assert(old<required && gentle>=required && exact.valid && exact.routeAligned && routedLimit>29.999);
    // Replay representative samples across the whole observed 14-25s dip.
    const std::array<std::array<double,3>,10> recorded{{
        {17.840527,186.156527,1.471222},
        {20.835030,215.980510,1.470413},
        {23.784162,245.214482,1.470214},
        {26.515734,272.322588,1.470565},
        {29.022738,297.351577,1.471338},
        {31.377180,321.093650,1.472479},
        {35.669083,365.321466,1.475633},
        {37.979882,389.823112,1.477606},
        {40.408332,416.114487,1.479515},
        {45.697324,475.144535,1.482996}
    }};
    for(const auto& q:recorded){
        auto pose=p;
        pose.position={q[0]+.5*std::cos(q[2]),q[1]+.5*std::sin(q[2]),.8};
        pose.rotation={std::cos(q[2]),-std::sin(q[2]),0,std::sin(q[2]),std::cos(q[2]),0,0,0,1};
        const auto rays=Probe::routePattern<double>(pose,260,map);
        const auto evidence=Probe::evaluate(rays,hit,id,100);
        assert(evidence.valid && evidence.routeAligned);
        assert(AdaptiveCruisePolicy::limit(30,15,evidence.distance-4.6,
               map.gentlePreviewDistance(q[0],q[1],q[2]))>29.999);
    }
    std::puts("PASS: 10 logged poses throughout former speed dip admit 30m/s with clear sampled returns");
    // Farthest centre ray must actually depart from original tangent.
    const auto i=routed.count-3;
    const double r=routed.required[i]-.25;
    assert(std::abs(r*(-std::sin(h)*routed.directions[3*i]+std::cos(h)*routed.directions[3*i+1]))>1);
    assert(std::abs(p.position[2]+r*routed.directions[3*i+2]-.5)<1e-10);
    hit[102]=routed.required[102]-1;id[102]=1;
    auto blocked=Probe::evaluate(routed,hit,id,100);
    assert(blocked.stop==CorridorProbeStop::Hit && blocked.distance<50);
    assert(AdaptiveCruisePolicy::limit(30,15,blocked.distance,gentle)==15);
    TrackCorridorPrior missing;
    assert(Probe::routePattern<double>(p,260,missing).count==0);
    assert(map.gentlePreviewDistance(81.491620,895.479582,1.487969)<40);
    const double beforeCorner=map.gentlePreviewDistance(70.046972,761.179508,1.484964);
    assert(beforeCorner<required);
    std::printf("PASS: genuine corner preview %.3f m; actual hit and missing map remain restrictive\n",beforeCorner);
}
