#include "geometry/TrackForwardHazardChecker.h"
#include "safety/StraightLineStopSupervisor.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <memory>
using namespace f1;
int main(){
    TrackCorridorPrior map;
    const auto root=std::filesystem::path(__FILE__).parent_path().parent_path().parent_path();
    assert(map.loadFile((root/"tracks/monza/monza_centerline.csv").string()));
    auto scan=std::make_unique<WorldObstacleSnapshot>();
    auto obstacle=[&](double x,double y){
        scan->clear();scan->valid=scan->complete=true;scan->timestamp=94.028;scan->scanSequence=1;
        ObstacleScanPose pose{};pose.valid=true;pose.timestamp=scan->timestamp;pose.sequence=1;
        LocalObstacleBounds box{};box.id=17;box.pointCount=30;
        box.minimum={x-.5,y-.5,0};box.maximum={x+.5,y+.5,1};
        scan->obstacles[0]=WorldObstacleGenerator{}.generate(box,pose,scan->timestamp,1);
        scan->obstacleCount=scan->inputClusterCount=1;
    };
    ForwardHazardQuery q{81.491620,895.479582,1.487969,2.85,2.85,1.2,1.2,100.0};
    const auto path=map.forwardPath(q.x,q.y,q.heading,100);
    assert(path.valid&&path.curved);
    // Synthetic one-metre cube at the distance of the reported tangent
    // hazard, using the exact logged vehicle pose and real Monza map.
    obstacle(q.x+38.7*std::cos(q.heading),q.y+38.7*std::sin(q.heading));
    const auto old=ForwardHazardChecker::evaluate(q,*scan,94.028);
    bool curved=false;
    const auto corrected=TrackForwardHazardChecker::evaluate(q,*scan,map,94.028,&curved);
    assert(old.hasObstacle()&&curved&&corrected.complete&&!corrected.hasObstacle());
    StraightLineStopSupervisor before,after;
    assert(before.update(9.991363,50,old,false,94.028).latched);
    assert(!after.update(9.991363,50,corrected,false,94.028).latched);
    std::printf("PASS: actual Monza pose, tangent-only synthetic obstruction %.3fm rejected by curved sweep\n",old.obstacleDistance);
    // A real obstruction on the curved path must still brake.
    std::size_t i=1;while(i+1<path.count&&path.poses[i].distance<30)++i;
    obstacle(path.poses[i].x,path.poses[i].y);
    auto hit=TrackForwardHazardChecker::evaluate(q,*scan,map,94.028,&curved);
    assert(curved&&hit.hasObstacle()&&hit.obstacleDistance<35);
    assert(after.update(9.991363,50,hit,false,94.028).latched);
    std::puts("PASS: on-path curve obstacle retains braking");
    obstacle(q.x,q.y);
    hit=TrackForwardHazardChecker::evaluate(q,*scan,map,94.028,&curved);
    assert(hit.status==ForwardHazardStatus::InitialStripOverlap);
    std::puts("PASS: initial overlap still detected");
    assert(!TrackForwardHazardChecker::evaluate(q,*scan,map,94.3).valid);
    scan->complete=false;
    assert(!TrackForwardHazardChecker::evaluate(q,*scan,map,94.028).complete);
    std::puts("PASS: stale and incomplete scan semantics");
    TrackCorridorPrior empty;
    scan->complete=true;
    assert(TrackForwardHazardChecker::evaluate(q,*scan,empty,94.028,&curved).hasObstacle()&&!curved);
    std::puts("PASS: missing map falls back to original check");
    // Check that the first straight retains the exact old distance.
    q.x=-.320123;q.y=1.087714;q.heading=1.47295358;
    obstacle(q.x+40*std::cos(q.heading),q.y+40*std::sin(q.heading));
    hit=TrackForwardHazardChecker::evaluate(q,*scan,map,94.028,&curved);
    const auto straight=ForwardHazardChecker::evaluate(q,*scan,94.028);
    assert(!curved&&hit.hasObstacle()&&hit.obstacleDistance==straight.obstacleDistance);
    std::puts("PASS: exact original straight distance and admission");
    std::puts("CURVED FORWARD HAZARD REGRESSION PASSED");
}
