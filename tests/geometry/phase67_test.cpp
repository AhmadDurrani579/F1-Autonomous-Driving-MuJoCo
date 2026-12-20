#include "planning/LocalAvoidanceSession.h"
#include "sensors/LiDARAsyncTiming.h"
#include "geometry/TrackCorridorPrior.h"
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <sstream>
#include <memory>
#include <vector>

using namespace f1;
static void scan(WorldObstacleSnapshot& s, double t, std::uint64_t seq,
                 double x, double y, bool obstacle = true) {
    s.clear(); s.timestamp = t; s.scanSequence = seq;
    s.valid = s.complete = true;
    if (!obstacle) return;
    ObstacleScanPose pose{}; pose.valid = true; pose.sequence = seq; pose.timestamp = t;
    LocalObstacleBounds bounds{};
    bounds.id = static_cast<std::uint32_t>(seq); // deliberately changing cluster ID
    bounds.pointCount = 30;
    bounds.minimum = {x-0.5,y-0.5,0};
    bounds.maximum = {x+0.5,y+0.5,1};
    s.obstacles[0] = WorldObstacleGenerator{}.generate(bounds,pose,t,seq);
    assert(s.obstacles[0].valid);
    s.obstacleCount = s.inputClusterCount = 1;
}
static MPCPredictionSnapshot prediction(double t, double x, double y=0) {
    MPCPredictionSnapshot p{};
    p.valid=true; p.sequence=1; p.timestamp=t; p.dt=.1; p.stateCount=11;
    for (std::size_t i=0;i<p.stateCount;++i) {
        p.states[i].time=i*p.dt; p.states[i].x=x+i*.5; p.states[i].y=y;
    }
    return p;
}
int main() {
    assert(LiDARAsyncTiming::shouldWait(1.11,1,true,3,2));
    assert(!LiDARAsyncTiming::shouldWait(1.11,1,true,3,3));
    assert(!LiDARAsyncTiming::shouldWait(1.08,1,true,3,2));
    assert(LiDARAsyncTiming::accept(1.14,1.0,1.0,true,.95));
    assert(!LiDARAsyncTiming::accept(1.151,1.0,1.0,true,.95));
    assert(!LiDARAsyncTiming::accept(1.14,1.0,1.01,true,.95));
    assert(!LiDARAsyncTiming::accept(1.14,1.0,1.0,true,1.0));
    assert(!LiDARAsyncTiming::accept(1.14,1.15,1.15,false,0));
    assert(!LiDARAsyncTiming::advanceSlot(false,true));
    assert(LiDARAsyncTiming::advanceSlot(true,true));
    assert(LiDARAsyncTiming::advanceSlot(false,false));
    std::puts("PASS: async deadline, bounded wait, metadata, retry and baseline scheduling");
    double previous=0;
    for (double speed : {5.,10.,15.,20.,30.,40.}) {
        const auto e=SpeedAdaptiveAvoidance::envelope(speed);
        assert(e.valid && e.transition>=previous);
        auto r=SpeedAdaptiveAvoidance::request(0,0,0,e.minimumDistance+5,e);
        const auto p=LocalAvoidanceTrajectoryGenerator::generate(r);
        assert(p.valid);
        assert(speed*speed*5.773502691896258*3.2/(e.transition*e.transition)<=3.0000001);
        assert(p.conservativeSteeringBound<=.4);
        previous=e.transition;
        std::printf("PASS: adaptive geometry %.0f m/s transition=%.2f m path=%.2f m\n",
                    speed,e.transition,p.pathLength);
    }
    assert(!SpeedAdaptiveAvoidance::envelope(41).valid);
    auto tracker=std::make_unique<ObstacleMotionTracker>();
    auto obstacles=std::make_unique<WorldObstacleSnapshot>();
    for (int i=0;i<8;++i) {
        scan(*obstacles,1.+i*.05,i+1,7.,4.8-i*.15);
        assert(tracker->update(*obstacles));
    }
    assert(tracker->movingCount()==1 && tracker->track(0).id==1);
    assert(tracker->track(0).vy < -2.9);
    assert(tracker->evaluate(prediction(1.35,0),1.35)==MotionAssessment::PredictedOverlap);
    assert(tracker->evaluate(prediction(1.35,0,-10),1.35)==MotionAssessment::NoPredictedOverlap);
    assert(tracker->evaluate(prediction(1.35,0),1.501)==MotionAssessment::Unknown);
    scan(*obstacles,1.4,9,0,0,false);
    assert(tracker->update(*obstacles) && tracker->movingCount()==1);
    std::puts("PASS: moving crossing, persistent ID, nonintersection, occlusion and stale rejection");
    tracker->reset();
    for(int i=0;i<6;++i) {
        scan(*obstacles,2.+i*.05,i+1,20.,4.);
        assert(tracker->update(*obstacles));
    }
    assert(tracker->movingCount()==0);
    std::puts("PASS: stationary world obstacle remains stationary");

    // Regression for the live abort at t=7.630: moving AABB centre
    // caused by changing visible points on a static planar surface.
    MotionSurface oldFace{}, shiftedFace{};
    for(int i=0;i<8;++i) for(int j=0;j<4;++j) {
        oldFace.points[oldFace.count++]={0.,i*.2,j*.2};
        shiftedFace.points[shiftedFace.count++]={0.,i*.2+.45,j*.2};
    }
    assert(!MotionSurfaceEvidence::assess(oldFace,shiftedFace,0,.45).supported);
    MotionSurface oldBox{}, movedBox{};
    for(int i=0;i<4;++i) for(int j=0;j<4;++j) {
        oldBox.points[oldBox.count++]={0.,i*.3,j*.3};
        oldBox.points[oldBox.count++]={i*.3,0.,j*.3};
    }
    movedBox=oldBox;
    for(std::size_t i=0;i<movedBox.count;++i) movedBox.points[i].y+=.6;
    const auto rigid=MotionSurfaceEvidence::assess(oldBox,movedBox,0,.6);
    assert(rigid.supported && rigid.translatedError<1e-8);
    assert(!MotionSurfaceEvidence::assess(oldBox,oldBox,0,.6).supported);
    std::puts("PASS: tangential visible patch rejected; actual rigid translation confirmed");

    // Exercise the actual point/cluster adapter, not just synthetic AABBs.
    struct Cloud { std::vector<ObstaclePoint3D> points; } cloud;
    struct Cluster { unsigned id; std::size_t pointCount; std::vector<int> indices; };
    std::vector<Cluster> clusters(1);
    auto evidence=std::make_unique<MotionSurfaceEvidence>();
    tracker->reset();
    for(int i=0;i<17;++i) {
        const double time=30+i*.05;
        auto seq=static_cast<std::uint64_t>(i+1);
        const double y=4.0-i*.15;
        scan(*obstacles,time,seq,7,y);
        ObstacleScanPose pose{};pose.valid=true;pose.sequence=seq;pose.timestamp=time;
        // A translating rigid L-shaped set of surface observations.
        cloud.points.clear();clusters[0].indices.clear();
        clusters[0].id=obstacles->obstacles[0].id;
        for(std::size_t j=0;j<oldBox.count;++j) {
            auto pt=oldBox.points[j];
            pt.x+=6.55;pt.y+=y-.45;
            clusters[0].indices.push_back(static_cast<int>(cloud.points.size()));
            cloud.points.push_back(pt);
        }
        clusters[0].pointCount=cloud.points.size();
        assert(evidence->build(*obstacles,pose,clusters,cloud));
        assert(tracker->update(*obstacles,&pose,nullptr,evidence.get()));
    }
    assert(tracker->movingCount()==1);
    MotionCollisionWitness witness;
    assert(tracker->evaluate(prediction(30.8,0),30.8,&witness)==MotionAssessment::PredictedOverlap);
    assert(witness.trackId!=0 && witness.vy<-2.9 && witness.translatedError<1e-8);
    clusters[0].indices[0]=-1;
    ObstacleScanPose invalidPose{};invalidPose.valid=true;invalidPose.sequence=17;invalidPose.timestamp=30.8;
    assert(!evidence->build(*obstacles,invalidPose,clusters,cloud));
    assert(!tracker->update(*obstacles,&invalidPose,nullptr,evidence.get()));
    assert(tracker->evaluate(prediction(30.8,0),30.8)==MotionAssessment::Unknown);
    std::puts("PASS: live surface adapter, motion witness and malformed evidence rejection");

    tracker->reset();
    for(int i=0;i<17;++i) {
        const double time=40+i*.05, center=4.0-i*.15;
        const auto seq=static_cast<std::uint64_t>(i+1);
        scan(*obstacles,time,seq,7,center);
        ObstacleScanPose pose{};pose.valid=true;pose.sequence=seq;pose.timestamp=time;
        assert(evidence->buildMetadata(*obstacles,pose));
        auto& surf=evidence->surface(0);surf=oldFace;
        for(std::size_t j=0;j<surf.count;++j) {
            surf.points[j].x+=7;surf.points[j].y+=center-.7;
        }
        assert(tracker->update(*obstacles,&pose,nullptr,evidence.get()));
    }
    assert(tracker->movingCount()==0);
    assert(tracker->evaluate(prediction(40.8,0),40.8)==MotionAssessment::NoPredictedOverlap);
    assert(obstacles->obstacleCount==1 && obstacles->complete);
    std::puts("PASS: changing static visible patch does not trigger the live motion forecast");

#ifdef _WIN32
    _putenv_s("F1_PHASE67","1"); _putenv_s("F1_AVOIDANCE_SPEED_LIMIT","5");
#else
    setenv("F1_PHASE67","1",1); setenv("F1_AVOIDANCE_SPEED_LIMIT","5",1);
#endif
    TrackCorridorPrior map;
    std::stringstream csv;
    csv<<"s_m,x_m,y_m,z_m,heading_rad,curvature_radpm,width_right_m,width_left_m\n";
    for(int i=0;i<=250;++i) csv<<i<<","<<i<<",0,0,0,0,6,6\n";
    assert(map.load(csv));
    auto corridor=std::make_unique<WorldCorridorSnapshot>();

    // Reproduce the recorded failure: guardrail windows and small roadside
    // fragments travel with the sensor despite stationary infrastructure.
    tracker->reset();
    for (int i=0;i<10;++i) {
        const double time=20+i*.05, ego=30+i*.2;
        const auto seq=static_cast<std::uint64_t>(i+1);
        ObstacleScanPose pose{}; pose.valid=true; pose.timestamp=time;
        pose.sequence=seq; pose.position={ego,0,0};
        scan(*obstacles,time,seq,ego+7,8);
        obstacles->clear(); obstacles->valid=obstacles->complete=true;
        obstacles->timestamp=time; obstacles->scanSequence=seq;
        auto append=[&](double x,double y,double lx,double ly,double h) {
            LocalObstacleBounds b{};b.id=static_cast<std::uint32_t>(obstacles->obstacleCount);
            b.pointCount=40;b.minimum={x-lx/2,y-ly/2,0};
            b.maximum={x+lx/2,y+ly/2,h};
            auto o=WorldObstacleGenerator{}.generate(b,pose,time,seq);
            assert(o.valid);
            obstacles->obstacles[obstacles->obstacleCount++]=o;
            ++obstacles->inputClusterCount;
        };
        append(0,8,20,.12,1.4);      // elongated guardrail
        append(0,-8,4.8,.05,.045);   // thin top rail
        append(5,-8,.55,.2,.95);     // compact ego-locked fragment
        append(10,0,2,1,1);         // true same-speed in-road object
        append(12,8-i*.1,1,1,1);     // true lateral approach outside road
        assert(map.build(ego,0,time,seq,*corridor));
        assert(tracker->update(*obstacles,&pose,corridor.get()));
        assert(tracker->nonRigidCount()==2);
    }
    assert(obstacles->obstacleCount==5 && obstacles->complete);
    assert(tracker->movingCount()==2);
    bool inRoad=false,lateral=false;
    for (std::size_t i=0;i<tracker->count();++i) {
        const auto& t=tracker->track(i);
        if (!t.moving) continue;
        if (std::abs(t.y)<.1 && t.vx>3.9) inRoad=true;
        if (t.y>6 && t.vy<-1.8) lateral=true;
    }
    assert(inRoad && lateral);
    std::puts("PASS: static rails and ego-locked roadside fragments do not invent motion");
    std::puts("PASS: true same-speed in-road object and lateral crossing remain tracked");
    // The untracked rail remains in the static collision check.
    auto obstacleTest=prediction(20.45,30,8);
    MPCFootprintPrediction footprint;
    assert(footprint.build(obstacleTest,20.45));
    const auto collision=PredictiveCollisionChecker{}.evaluate(footprint,*obstacles,20.45);
    assert(collision.hasCollision());
    std::puts("PASS: original static collision geometry remains active for filtered tracks");
    for (double speed : {10.,15.}) {
        const auto e=SpeedAdaptiveAvoidance::envelope(speed);
        const double gap=e.minimumDistance+8;
        scan(*obstacles,2.8,9,30+2.85+gap+0.5,0,true);
        assert(map.build(30,0,2.8,9,*corridor));
        const auto r=SpeedAdaptiveAvoidance::request(30,0,0,gap,e);
        const auto candidate=LocalAvoidanceSession::select(
            r,*obstacles,*corridor,2.8,nullptr,e.corridorLookahead,speed);
        assert(candidate.valid && candidate.trajectory.targetSpeed==speed);
        std::printf("PASS: %.0f m/s candidate geometry with observed obstacle and map corridor\n",speed);
    }
    // Near the return endpoint, validating a synthetic tangent can stop
    // a manoeuvre even though the real remaining path is unobstructed.
    const auto returnRequest=SpeedAdaptiveAvoidance::request(
        20,0,0,18,SpeedAdaptiveAvoidance::envelope(5));
    const auto returnPath=LocalAvoidanceTrajectoryGenerator::generate(returnRequest);
    assert(returnPath.valid);
    const auto end=returnPath.points[returnPath.pointCount-1];
    const std::size_t start=returnPath.pointCount-20;
    scan(*obstacles,2.9,9,end.x+9,0);
    assert(map.build(end.x-5,0,2.9,9,*corridor));
    const auto extended=LocalAvoidanceValidator::evaluate(
        returnRequest,*obstacles,*corridor,2.9,.50,{},start,16);
    assert(!extended.valid && extended.status==
        LocalAvoidanceValidationStatus::CollisionDetected);
    const auto remaining=LocalAvoidanceValidator::evaluate(
        returnRequest,*obstacles,*corridor,2.9,.25,{},start,16,nullptr,
        AvoidanceValidationExtent::ActualPath);
    assert(remaining.valid && remaining.corridorFullyValidated);
    assert(remaining.checkedSegments==returnPath.pointCount-1-start);
    // A genuine obstacle ahead continues to be checked by the actual MPC.
    MPCFootprintPrediction futureOccupancy;
    assert(futureOccupancy.build(prediction(2.9,end.x+2),2.9));
    assert(PredictiveCollisionChecker{}.evaluate(
        futureOccupancy,*obstacles,2.9).hasCollision());
    scan(*obstacles,2.9,9,end.x,0);
    const auto blocked=LocalAvoidanceValidator::evaluate(
        returnRequest,*obstacles,*corridor,2.9,.25,{},start,16,nullptr,
        AvoidanceValidationExtent::ActualPath);
    assert(!blocked.valid && blocked.status==
        LocalAvoidanceValidationStatus::CollisionDetected);
    assert(blocked.rejectedObstacleId==9 && blocked.rejectedObstacleIndex==0);
    std::puts("PASS: actual remaining path excludes fictitious extension; real and forecast collisions still reject");

    // A separate planning reserve is tested against a straight portion
    // of the true path; the footprint inflation remains in both checks.
    const double margin=remaining.interpolationMargin;
    scan(*obstacles,2.9,9,end.x+2,1.2+.5+margin+.38);
    const auto reserve=LocalAvoidanceValidator::evaluate(
        returnRequest,*obstacles,*corridor,2.9,.50,{},returnPath.pointCount-2,16,nullptr,
        AvoidanceValidationExtent::ActualPath);
    const auto execution=LocalAvoidanceValidator::evaluate(
        returnRequest,*obstacles,*corridor,2.9,.25,{},returnPath.pointCount-2,16,nullptr,
        AvoidanceValidationExtent::ActualPath);
    assert(!reserve.valid && reserve.status==
        LocalAvoidanceValidationStatus::InsufficientClearance);
    assert(execution.valid && execution.minimumClearance>=.25);
    scan(*obstacles,2.9,9,end.x+2,1.2+.5+margin+.12);
    const auto tooClose=LocalAvoidanceValidator::evaluate(
        returnRequest,*obstacles,*corridor,2.9,.25,{},returnPath.pointCount-2,16,nullptr,
        AvoidanceValidationExtent::ActualPath);
    assert(!tooClose.valid && tooClose.status==
        LocalAvoidanceValidationStatus::InsufficientClearance);
    std::puts("PASS: planning reserve and execution clearance distinct; hard clearance boundary retained");
    LocalAvoidanceSession session;
    auto prepare=[&](double time,std::uint64_t seq,double x,double y,double h,
                     bool present,double obstacleX,bool brake=false) {
        scan(*obstacles,time,seq,obstacleX,0,present);
        assert(map.build(x,y,time,seq,*corridor));
        ForwardHazardQuery q{};q.x=x;q.y=y;q.heading=h;
        q.front=q.rear=2.85;q.left=q.right=1.2;q.lookaheadDistance=100;
        auto hazard=ForwardHazardChecker::evaluate(q,*obstacles,time);
        session.prepare(x,y,h,5,hazard,*obstacles,*corridor,true,brake,false,time);
    };
    prepare(3,10,20,0,0,true,42);
    assert(session.tracking());
    const auto endpoint=session.trajectory().points[session.trajectory().pointCount-1];
    prepare(11,11,endpoint.x-.5,0,0,true,endpoint.x+9);
    assert(session.readyForHandover());
    session.beginHandover(11,0);
    session.validateControl(prediction(11,endpoint.x-.5),*obstacles,*corridor,true,11);
    assert(!session.executing()&&!session.aborted());
    prepare(11.05,12,endpoint.x,0,0,true,endpoint.x+22);
    assert(!session.executing());
    prepare(11.1,13,endpoint.x,0,0,true,endpoint.x+22,true);
    assert(!session.executing());
    prepare(11.15,14,endpoint.x,0,0,true,endpoint.x+22);
    prepare(11.2,15,endpoint.x,0,0,true,endpoint.x+22);
    prepare(11.25,16,endpoint.x,0,0,true,endpoint.x+22);
    assert(session.tracking());
    session.abort(11.3,"TEST");
    prepare(12,17,endpoint.x,0,0,true,endpoint.x+22);
    assert(session.aborted());
    std::puts("PASS: repeat manoeuvre, distinct scan recovery and abort latch");
}
