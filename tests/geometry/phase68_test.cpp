#include "sensors/ForwardLiDARPair.h"
#include "geometry/ExtendedClusterPartition.h"
#include "geometry/FlatMapGroundResidual.h"
#include "geometry/PCLWorldObstacleAdapter.h"
#include "planning/Phase68SpeedPolicy.h"
#include "planning/SpeedAdaptiveAvoidance.h"
#include "planning/LocalAvoidanceSession.h"
#include "geometry/TrackCorridorPrior.h"
#include <cassert>
#include <memory>
#include <sstream>
#include <vector>
#include <map>
#include <cstdio>
#include <filesystem>

using namespace f1;

int main() {
    LiDARConfig surroundConfig;
    const auto cfg=ForwardLiDARPair::profile(surroundConfig);
    assert(cfg.scanning.horizontalSamples==512 && cfg.scanning.verticalChannels==32);
    assert(cfg.scanning.horizontalFovDeg==60.0 && cfg.scanning.verticalMaxDeg==3.0);
    assert(cfg.hardware.siteName==surroundConfig.hardware.siteName);
    assert(cfg.hardware.frameId==surroundConfig.hardware.frameId);
    LiDARData surround, front;
    LiDARScanPose a,b;
    a.valid=b.valid=true;
    a.timestamp=b.timestamp=surround.timestamp=front.timestamp=1;
    surround.valid=front.valid=true;
    surround.sequence=front.sequence=1;
    surround.totalRays=front.totalRays=16384;
    front.verticalChannels=32; front.horizontalSamples=512;
    surround.points.resize(2); surround.validPoints=2;
    surround.ranges.resize(16384,7.0f);
    surround.rayStatuses.resize(16384);
    front.points.resize(3); front.validPoints=3;
    for(auto& point:front.points){point.x=10;point.range=10;}
    front.acquisitionTimeMs=20; surround.acquisitionTimeMs=30;
    auto wrong=front; wrong.timestamp=1.1;
    assert(!ForwardLiDARPair::attach(surround,a,std::move(wrong),b));
    assert(!surround.forwardValid && surround.forwardPoints.empty());
    b.position[0]=1;
    assert(!ForwardLiDARPair::attach(surround,a,LiDARData(front),b));
    b=a;
    wrong=front; wrong.points[0].range=0;
    assert(!ForwardLiDARPair::attach(surround,a,std::move(wrong),b));
    assert(ForwardLiDARPair::attach(surround,a,std::move(front),b));
    assert(surround.forwardValid && surround.forwardPoints.size()==3);
    assert(surround.points.size()==2 && surround.validPoints==2 &&
           surround.ranges.size()==16384 && surround.rayStatuses.size()==16384 &&
           surround.ranges[0]==7.f && surround.acquisitionTimeMs==50);
    std::puts("PASS: paired pose/time validation, separate organized scan and forward points");

    // Reproduce a long connected U-shaped roadside component. Its whole
    // AABB occupies the empty racing lane even though the measurements do not.
    struct Cloud {std::vector<ObstaclePoint3D> points;} cloud;
    std::vector<int> ids;
    auto add=[&](double x,double y,double z) {
        ids.push_back(static_cast<int>(cloud.points.size()));
        cloud.points.push_back({x,y,z});
    };
    for(int i=0;i<=212;++i) {
        add(i*.25,-4.2,.5);add(i*.25,4.2,.5);
    }
    for(int j=1;j<34;++j)add(53,-4.2+j*.25,.5);
    std::vector<ExtendedClusterPartition::Piece> pieces;
    assert(ExtendedClusterPartition::partition(cloud,ids,.5,1024,pieces));
    std::vector<int> retained;
    ObstacleScanPose occPose{};occPose.valid=true;occPose.sequence=1;occPose.timestamp=1;
    auto occupied=std::make_unique<WorldObstacleSnapshot>();
    occupied->valid=occupied->complete=true;occupied->timestamp=1;occupied->scanSequence=1;
    for(auto& part:pieces) {
        assert(part.extended && part.bounds.pointCount==part.indices.size());
        retained.insert(retained.end(),part.indices.begin(),part.indices.end());
        part.bounds.id=static_cast<std::uint32_t>(occupied->obstacleCount);
        part.bounds.extendedFragment=true;
        auto geom=WorldObstacleGenerator{}.generate(part.bounds,occPose,1,1);
        assert(geom.valid && geom.extendedFragment);
        occupied->obstacles[occupied->obstacleCount++]=geom;
    }
    std::sort(retained.begin(),retained.end());assert(retained==ids);
    occupied->inputClusterCount=occupied->obstacleCount;
    MPCPredictionSnapshot straight{};straight.valid=true;straight.timestamp=1;
    straight.sequence=1;straight.dt=.1;straight.stateCount=11;
    for(std::size_t i=0;i<straight.stateCount;++i){
        straight.states[i].x=10+i*3;straight.states[i].time=i*.1;
    }
    MPCFootprintPrediction sweep;assert(sweep.build(straight,1));
    assert(!PredictiveCollisionChecker{}.evaluate(sweep,*occupied,1).hasCollision());
    // The old oversized box would have filled the lane.
    auto old=std::make_unique<WorldObstacleSnapshot>();
    old->valid=old->complete=true;old->timestamp=1;old->scanSequence=1;
    LocalObstacleBounds full{};full.minimum={0,-4.2,.5};full.maximum={53,4.2,.5};
    full.pointCount=ids.size();
    old->obstacleCount=old->inputClusterCount=1;
    old->obstacles[0]=WorldObstacleGenerator{}.generate(full,occPose,1,1);
    assert(PredictiveCollisionChecker{}.evaluate(sweep,*old,1).hasCollision());
    auto mover=std::make_unique<ObstacleMotionTracker>();
    assert(mover->update(*occupied));
    assert(mover->nonRigidCount()==occupied->obstacleCount && mover->movingCount()==0);
    // A real connected branch reaching the path must still cause a collision.
    for(int j=0;j<=17;++j)add(22,4.2-j*.25,.5);
    assert(ExtendedClusterPartition::partition(cloud,ids,.5,1024,pieces));
    occupied->obstacleCount=0;
    for(auto& part:pieces) {
        part.bounds.extendedFragment=true;
        occupied->obstacles[occupied->obstacleCount++]=
            WorldObstacleGenerator{}.generate(part.bounds,occPose,1,1);
    }
    occupied->inputClusterCount=occupied->obstacleCount;
    assert(PredictiveCollisionChecker{}.evaluate(sweep,*occupied,1).hasCollision());
    assert(!ExtendedClusterPartition::partition(cloud,ids,.5,1,pieces));
    std::vector<int> compact{0,2,4};
    assert(ExtendedClusterPartition::partition(cloud,compact,.5,1024,pieces));
    assert(pieces.size()==1 && !pieces[0].extended && pieces[0].indices==compact);
    struct MockVec {
        double a=0,b=0,c=0;
        double x() const{return a;} double y() const{return b;} double z() const{return c;}
    };
    struct MockCluster {
        unsigned id=0; std::size_t pointCount=10;
        MockVec minPoint{1,4,.1},maxPoint{2,4.3,1};
        bool extendedFragment=true;
    };
    std::vector<MockCluster> mock(1);
    assert(PCLWorldObstacleAdapter{}.build(mock,occPose,1,1,true,true,*occupied));
    assert(occupied->complete && occupied->obstacles[0].extendedFragment);
    mock[0].extendedFragment=false;
    assert(PCLWorldObstacleAdapter{}.build(mock,occPose,1,1,true,true,*occupied));
    assert(!occupied->obstacles[0].extendedFragment);
    std::puts("PASS: extended cluster partition preserves every point, open lane, actual overlap and capacity rejection");

    // Reproduce the logged road-height cluster and preserve above-band objects.
    Cloud ground, residual;
    ObstacleScanPose groundPose{};groundPose.valid=true;groundPose.sequence=1;
    groundPose.timestamp=1;groundPose.position[2]=.81;
    for(int i=0;i<200;++i)ground.points.push_back({double(i)*.1,0,-.81});
    assert(FlatMapGroundResidual::confirmed(ground,groundPose));
    residual.points={{5.196,118.08,-.834},{10.203,119.571,-.784}};
    std::vector<int> residualIds{0,1};
    assert(FlatMapGroundResidual::wholeGroup(residual,residualIds,groundPose));
    residual.points.push_back({8,118,-.71}); // 10cm object
    residualIds.push_back(2);
    assert(!FlatMapGroundResidual::wholeGroup(residual,residualIds,groundPose));
    residualIds={0,1};groundPose.position[2]=1.2;
    assert(!FlatMapGroundResidual::confirmed(ground,groundPose));
    assert(!FlatMapGroundResidual::wholeGroup(residual,residualIds,groundPose));
    std::puts("PASS: verified flat-map ground residual; elevated object and wrong ground pose retained");
    // Replay the failure mode: low returns in an extended cell gain +/-25cm
    // synthetic height from partition padding. Another cell in the same
    // connected component contains real elevated returns and must remain.
    groundPose=occPose;
    Cloud flatGround, extendedRoad;
    for (int i=0;i<200;++i) flatGround.points.push_back({i*.1,0,0});
    std::vector<int> extendedIds;
    for (int i=0;i<40;++i) {
        extendedIds.push_back(int(extendedRoad.points.size()));
        extendedRoad.points.push_back({10+i*.25,0,i%2 ? .002 : -.002});
    }
    // Keep a mixed cell and a separate elevated fragment occupied.
    extendedIds.push_back(int(extendedRoad.points.size()));
    extendedRoad.points.push_back({18.25,0,.10});
    extendedIds.push_back(int(extendedRoad.points.size()));
    extendedRoad.points.push_back({20.25,0,.50});
    assert(ExtendedClusterPartition::partition(extendedRoad,extendedIds,.5,1024,pieces));
    struct ResidualCluster {
        unsigned id=0; std::vector<int> indices;
        std::size_t pointCount=0; bool extendedFragment=false;
        LocalObstacleBounds bounds;
    };
    std::vector<ResidualCluster> groups;
    for (const auto& piece:pieces) {
        assert(piece.extended);
        groups.push_back({static_cast<unsigned>(groups.size()),piece.indices,
                          piece.indices.size(),piece.extended,piece.bounds});
    }
    assert(groups.front().bounds.minimum.z<-.24 &&
           groups.front().bounds.maximum.z>.24);
    auto unchanged=groups;
    auto invalidPose=groundPose; invalidPose.valid=false;
    assert(FlatMapGroundResidual::removeConfirmed(flatGround,extendedRoad,
               invalidPose,unchanged).groups==0 && unchanged.size()==groups.size());
    const auto removed=FlatMapGroundResidual::removeConfirmed(
        flatGround,extendedRoad,groundPose,groups);
    assert(removed.extendedGroups==removed.groups && removed.groups>0);
    assert(groups.size()==2 && removed.points+groups[0].pointCount+
           groups[1].pointCount==extendedIds.size());
    occupied->obstacleCount=0;
    for (std::size_t i=0;i<groups.size();++i) {
        assert(groups[i].id==i);
        auto bounds=groups[i].bounds; bounds.extendedFragment=true;
        occupied->obstacles[occupied->obstacleCount++]=
            WorldObstacleGenerator{}.generate(bounds,occPose,1,1);
    }
    occupied->inputClusterCount=occupied->obstacleCount;
    assert(PredictiveCollisionChecker{}.evaluate(sweep,*occupied,1).hasCollision());
    // All remaining points are ground in this variant.
    for (auto& point:extendedRoad.points) point.z=0;
    const auto rest=FlatMapGroundResidual::removeConfirmed(
        flatGround,extendedRoad,groundPose,groups);
    assert(rest.groups==2 && groups.empty());
    std::puts("PASS: padded extended road cells removed; mixed and elevated cells retain collision");



    assert(Phase68SpeedPolicy::manoeuvreSpeed(5,5,20)==5);
    assert(Phase68SpeedPolicy::manoeuvreSpeed(10,10,40)<10);
    assert(Phase68SpeedPolicy::manoeuvreSpeed(15,15,78)==10);
    assert(Phase68SpeedPolicy::manoeuvreSpeed(15,15,17)==0);
    assert(Phase68SpeedPolicy::manoeuvreSpeed(10,10,17)==0);
    assert(Phase68SpeedPolicy::manoeuvreSpeed(20,20,150)==0);
    for (double speed : {10.,15.}) {
       auto e=SpeedAdaptiveAvoidance::envelope(speed+.5);
       auto r=SpeedAdaptiveAvoidance::request(0,0,0,e.maximumDistance-1,e);
       auto path=LocalAvoidanceTrajectoryGenerator::generate(r);
       assert(path.valid);
       assert((speed+.5)*(speed+.5)*5.773502691896258*3.2/(e.transition*e.transition)<=3.000001);
    }
    std::puts("PASS: high-speed geometry bounds preserved and late approach rejected");

    // Geometry-level sampling coverage: 2m wide / 1m tall planar face,
    // level sensor, 0.81m mounting height; sweep sub-grid phase.
    // Not a claim about live PCL or actual detection range.
    auto minCluster=[](const LiDARConfig& c,double d) {
        constexpr double pi=3.14159265358979323846;
        const double hs=c.scanning.horizontalFovDeg/c.scanning.horizontalSamples*pi/180;
        const double vs=(c.scanning.verticalMaxDeg-c.scanning.verticalMinDeg)/
            (c.scanning.verticalChannels-1)*pi/180;
        std::size_t worst=100000;
        for(int h=0;h<10;++h) for(int v=0;v<10;++v) {
            struct Cell {double y=0,z=0;int n=0;};
            std::map<std::pair<int,int>,Cell> vox;
            for (int i=-int(2/d/hs)-2;i<=int(2/d/hs)+2;++i) {
                double az=(i+h*.1)*hs,y=d*std::tan(az);
                if(std::abs(y)>1) continue;
                for(int j=-int(2/d/vs)-2;j<=int(2/d/vs)+2;++j) {
                    double z=.81+d*std::tan((j+v*.1)*vs)/std::cos(az);
                    if(z<=.1||z>1)continue;
                    auto& cell=vox[{int(std::floor(y/.2)),int(std::floor(z/.2))}];
                    cell.y+=y;cell.z+=z;++cell.n;
                }
            }
            std::vector<std::pair<double,double>> pts;
            for(auto& item:vox)pts.push_back({item.second.y/item.second.n,item.second.z/item.second.n});
            std::vector<bool> used(pts.size());
            std::size_t biggest=0;
            for(std::size_t i=0;i<pts.size();++i) {
                if(used[i])continue;
                std::vector<std::size_t> queue{i};used[i]=true;
                for(std::size_t k=0;k<queue.size();++k)
                    for(std::size_t j=0;j<pts.size();++j)
                        if(!used[j] && std::hypot(pts[j].first-pts[queue[k]].first,
                            pts[j].second-pts[queue[k]].second)<=.5){
                            used[j]=true;queue.push_back(j);
                        }
                biggest=std::max(biggest,queue.size());
            }
            worst=std::min(worst,biggest);
        }
        return worst;
    };
    surroundConfig.scanning.horizontalSamples=256;
    surroundConfig.scanning.verticalChannels=64;
    assert(minCluster(surroundConfig,80)<5);
    const auto far=minCluster(cfg,85);
    assert(far>=5);
    std::printf("PASS: idealized 85m face, worst-phase connected voxel cluster=%zu\n",far);

#ifdef _WIN32
    _putenv_s("F1_PHASE67","1"); _putenv_s("F1_PHASE68","1");
#else
    setenv("F1_PHASE67","1",1); setenv("F1_PHASE68","1",1);
#endif
    TrackCorridorPrior map;
    std::stringstream csv;
    csv<<"s_m,x_m,y_m,z_m,heading_rad,curvature_radpm,width_right_m,width_left_m\n";
    for(int i=0;i<=500;++i)csv<<i<<","<<i<<",0,0,0,0,6,6\n";
    assert(map.load(csv));
    auto obstacles=std::make_unique<WorldObstacleSnapshot>();
    auto corridor=std::make_unique<WorldCorridorSnapshot>();
    for(double speed:{10.,15.}) {
#ifdef _WIN32
        _putenv_s("F1_AVOIDANCE_SPEED_LIMIT",speed==10?"10":"15");
#else
        setenv("F1_AVOIDANCE_SPEED_LIMIT",speed==10?"10":"15",1);
#endif
        const double gap=speed==10?40:78;
        ObstacleScanPose pose{};pose.valid=true;pose.sequence=1;pose.timestamp=1;
        LocalObstacleBounds b{};b.id=1;b.pointCount=20;
        b.minimum={30+2.85+gap,-1,0};b.maximum={32+2.85+gap,1,1};
        obstacles->clear();obstacles->valid=obstacles->complete=true;
        obstacles->timestamp=1;obstacles->scanSequence=1;
        obstacles->obstacles[0]=WorldObstacleGenerator{}.generate(b,pose,1,1);
        obstacles->obstacleCount=obstacles->inputClusterCount=1;
        assert(map.build(30,0,1,1,*corridor));
        ForwardHazardQuery q{};q.x=30;q.heading=0;q.front=q.rear=2.85;
        q.left=q.right=1.2;q.lookaheadDistance=100;
        auto hazard=ForwardHazardChecker::evaluate(q,*obstacles,1);
        LocalAvoidanceSession session;
        session.prepare(30,0,0,speed,hazard,*obstacles,*corridor,true,false,false,1);
        assert(session.tracking());
        assert(session.targetSpeed()<speed);
        const auto request=SpeedAdaptiveAvoidance::request(
            30,0,0,gap,SpeedAdaptiveAvoidance::envelope(speed+.5),true);
        assert(request.approachLength>5);
        const auto path=LocalAvoidanceTrajectoryGenerator::generate(request);
        assert(path.valid);
        bool afterLead=false;
        for(std::size_t i=0;i<path.pointCount;++i) {
            const auto& point=path.points[i];
            if(point.forwardProgress<=request.approachLength+1e-9) {
                assert(std::abs(point.lateralOffset)<1e-9 &&
                       std::abs(point.steering)<1e-9);
            } else if(std::abs(point.lateralOffset)>1e-4) afterLead=true;
        }
        assert(afterLead);
        const auto early=SpeedAdaptiveAvoidance::request(
            30,0,0,gap,SpeedAdaptiveAvoidance::envelope(speed+.5));
        assert(early.approachLength==0);
        // The lead is part of the actual generated and collision-checked route.
        LocalObstacleBounds block{};block.id=3;block.pointCount=10;
        block.minimum={32,-.5,0};block.maximum={33,.5,1};
        const auto saved=obstacles->obstacles[0];
        obstacles->obstacles[0]=WorldObstacleGenerator{}.generate(block,pose,1,1);
        assert(!LocalAvoidanceValidator::evaluate(request,*obstacles,*corridor,1).valid);
        obstacles->obstacles[0]=saved;
        std::printf("PASS: %.0f m/s straight lead %.3f m, zero steering and occupied lead rejection\n",
                    speed,request.approachLength);
        // Higher initial speed is valid during planned deceleration.
        session.prepare(30,0,0,speed,hazard,*obstacles,*corridor,true,false,false,1);
        assert(session.tracking());
        session.prepare(30,0,0,speed+1,hazard,*obstacles,*corridor,true,false,false,1);
        assert(session.aborted());
        std::printf("PASS: %.0f m/s integrated candidate, lower pass target, overspeed abort\n",speed);
    }
    // Repeat the logged failure mechanism on the actual Monza map.
    // The second anchor is reconstructed from the adjacent pose logs;
    // use the measured 51.332m gap with a 0.025rad recovery heading error.
    TrackCorridorPrior monza;
    const auto monzaPath=std::filesystem::path(__FILE__).parent_path().parent_path().parent_path()/
        "tracks/monza/monza_centerline.csv";
    assert(monza.loadFile(monzaPath.string()));
    const double rx=21.56,ry=224.64,now=25.0;
    const auto alignment=monza.alignment(rx,ry);
    assert(alignment.valid && std::abs(alignment.heading-1.47)<.01);
    assert(monza.build(rx,ry,now,9,*corridor,160.0));
    obstacles->clear();obstacles->valid=obstacles->complete=true;
    obstacles->timestamp=now;obstacles->scanSequence=9;
    auto drifting=SpeedAdaptiveAvoidance::request(rx,ry,alignment.heading-.025,
         51.332,SpeedAdaptiveAvoidance::envelope(15.5),true);
    drifting.lateralOffset=-3.2;
    const auto drift=LocalAvoidanceValidator::evaluate(drifting,*obstacles,*corridor,now);
    assert(!drift.valid && drift.status==LocalAvoidanceValidationStatus::CorridorRejected);
    auto aligned=SpeedAdaptiveAvoidance::request(rx,ry,alignment.heading,
         51.332,SpeedAdaptiveAvoidance::envelope(11.081),true);
    aligned.lateralOffset=-3.2;
    ObstacleScanPose replayPose{}; replayPose.valid=true;
    replayPose.timestamp=now;replayPose.sequence=9;
    LocalObstacleBounds secondBox{};secondBox.id=2;secondBox.pointCount=30;
    secondBox.minimum={26.25073634,278.63940070,0};
    secondBox.maximum={28.25073634,280.63940070,1};
    obstacles->obstacles[0]=WorldObstacleGenerator{}.generate(secondBox,replayPose,now,9);
    obstacles->obstacleCount=obstacles->inputClusterCount=1;
    const auto good=LocalAvoidanceValidator::evaluate(aligned,*obstacles,*corridor,now);
    assert(good.valid && good.corridorFullyValidated);
    std::puts("PASS: actual Monza map rejects drifting second trajectory; aligned route fully contained");

    // Actual failed pose from full-lap-adaptive-30, t=48.436.
    const auto rejoin=monza.alignment(50.204769,521.046634);
    const double measuredError=0.5157173584977561;
    assert(rejoin.valid && std::abs(rejoin.lateral)>.50);
    assert(LocalAvoidanceSession::canCaptureRacingLine(measuredError,rejoin,1.490470,true));
    assert(!LocalAvoidanceSession::canCaptureRacingLine(measuredError,rejoin,1.590470,true));
    assert(!LocalAvoidanceSession::canCaptureRacingLine(measuredError,rejoin,1.490470,false));
    assert(!LocalAvoidanceSession::canCaptureRacingLine(measuredError,{},1.490470,true));
    assert(!LocalAvoidanceSession::canCaptureRacingLine(1.0,rejoin,1.490470,true));
    assert(!LocalAvoidanceSession::canCaptureRacingLine(NAN,rejoin,1.490470,true));
    std::puts("PASS: logged second-pass pose qualifies for bounded mapped capture; unsafe inputs rejected");

    // Exercise the actual repeated-session state transitions at 15m/s.
    LocalAvoidanceSession repeated;
    auto frame=[&](double t,std::uint64_t seq,double x,double h,double yaw,double speed,double gap) {
        obstacles->clear();obstacles->valid=obstacles->complete=true;
        obstacles->timestamp=t;obstacles->scanSequence=seq;
        ObstacleScanPose pose{};pose.valid=true;pose.timestamp=t;pose.sequence=seq;
        LocalObstacleBounds box{};box.id=1;box.pointCount=20;
        box.minimum={x+2.85+gap,-1,0};box.maximum={x+4.85+gap,1,1};
        obstacles->obstacles[0]=WorldObstacleGenerator{}.generate(box,pose,t,seq);
        obstacles->obstacleCount=obstacles->inputClusterCount=1;
        assert(map.build(x,0,t,seq,*corridor,160.0));
        ForwardHazardQuery q{};q.x=x;q.heading=h;q.front=q.rear=2.85;
        q.left=q.right=1.2;q.lookaheadDistance=100;
        auto hazard=ForwardHazardChecker::evaluate(q,*obstacles,t);
        repeated.prepare(x,0,h,speed,hazard,*obstacles,*corridor,true,false,false,t,
                         nullptr,nullptr,map.alignment(x,0),yaw);
    };
    frame(30,100,30,0,0,15,78);
    assert(repeated.tracking());
    const double endX=repeated.trajectory().points[repeated.trajectory().pointCount-1].x;
    frame(31,101,endX-.5,0,0,10,51);
    assert(repeated.readyForHandover());
    auto legacyReject = repeated;
    legacyReject.beginHandover(31,.516);
    assert(legacyReject.aborted());
    repeated.beginHandover(31,.516,{0,.516,true},.005);
    assert(repeated.executing() && !repeated.tracking() && repeated.joiningRacingLine());
    MPCPredictionSnapshot nominal{};nominal.valid=true;nominal.timestamp=31;
    nominal.sequence=2;nominal.dt=.1;nominal.stateCount=11;
    for(std::size_t i=0;i<nominal.stateCount;++i) {
        nominal.states[i].time=i*.1;nominal.states[i].x=endX-.5+i;
    }
    auto unsafeCapture = repeated;
    auto collisionScan = std::make_unique<WorldObstacleSnapshot>(*obstacles);
    ObstacleScanPose capturePose{}; capturePose.valid=true;
    capturePose.timestamp=31; capturePose.sequence=101;
    LocalObstacleBounds captureBox{}; captureBox.id=99; captureBox.pointCount=10;
    captureBox.minimum={endX+2,-1,0}; captureBox.maximum={endX+4,1,1};
    collisionScan->obstacles[0]=WorldObstacleGenerator{}.generate(captureBox,capturePose,31,101);
    unsafeCapture.validateControl(nominal,*collisionScan,*corridor,true,31);
    assert(unsafeCapture.aborted());
    std::puts("PASS: mapped capture still rejects predicted physical overlap");
    repeated.validateControl(nominal,*obstacles,*corridor,true,31);
    assert(repeated.recovering() && repeated.joiningRacingLine());
    frame(31.1,102,endX, .04,.14,10,51);
    frame(31.2,103,endX, .04,.14,10,50);
    frame(31.3,104,endX, .04,.14,10,49);
    assert(repeated.recovering() && !repeated.tracking());
    frame(31.4,105,endX,.006,.01,10,48);
    frame(31.5,106,endX,.006,.01,10,47);
    assert(repeated.recovering());
    frame(31.6,107,endX,.006,.01,10,40);
    assert(repeated.tracking() && !repeated.joiningRacingLine());
    assert(std::abs(repeated.trajectory().points.front().heading)<1e-9);
    std::puts("PASS: repeated avoidance waits for settled nominal heading, then selects fully mapped path");

}
