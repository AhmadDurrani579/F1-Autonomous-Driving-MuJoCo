#pragma once
#include "ForwardHazardChecker.h"
#include "TrackCorridorPrior.h"
#include "MPCFootprintPrediction.h"
#include "ConvexPolygonCollision.h"

namespace f1 {
// Map supplies path shape only. Collision evidence always comes from the
// synchronized LiDAR snapshot. No obstacle identities or map occupancy are used.
class TrackForwardHazardChecker {
public:
    static ForwardHazardResult evaluate(const ForwardHazardQuery& query,
            const WorldObstacleSnapshot& scan,const TrackCorridorPrior& map,
            double now,bool* curvedUsed=nullptr) noexcept {
        if(curvedUsed)*curvedUsed=false;
        if(!query.isValid() || !scan.isCompleteAndFresh(now))
            return ForwardHazardChecker::evaluate(query,scan,now);
        const auto path=map.forwardPath(query.x,query.y,query.heading,query.lookaheadDistance);
        // Preserve the proven exact straight-query behaviour and conservative
        // fallback when map alignment/coverage is not trustworthy.
        if(!path.valid || !path.curved || path.count>MPCPredictionSnapshot::kMaxHorizon+1)
            return ForwardHazardChecker::evaluate(query,scan,now);
        MPCPredictionSnapshot spatial{};
        spatial.valid=true;spatial.timestamp=now;spatial.sequence=scan.scanSequence;
        spatial.dt=1;spatial.stateCount=path.count;
        for(std::size_t i=0;i<path.count;++i){
            const auto& p=path.poses[i];auto& s=spatial.states[i];
            s.x=p.x;s.y=p.y;s.heading=p.heading;
            s.time=p.distance; // spatial parameter only, never used as TTC
        }
        MPCFootprintPrediction swept{};
        // Modest positional reserve for interpolated road heading and pose.
        const VehicleFootprintDimensions dimensions{query.front+.15,query.rear+.15,
            query.left+.20,query.right+.20};
        if(!swept.build(spatial,now,dimensions))
            return ForwardHazardChecker::evaluate(query,scan,now);
        // Always preserve immediate tangent/initial-overlap protection.
        auto near=query;near.lookaheadDistance=std::min(3.0,query.lookaheadDistance);
        auto out=ForwardHazardChecker::evaluate(near,scan,now);
        out.lookaheadDistance=query.lookaheadDistance;
        if(!out.valid || !out.complete || scan.obstacleCount>scan.obstacles.size())
            return ForwardHazardChecker::evaluate(query,scan,now);
        for(std::size_t j=0;j<swept.segmentCount;++j){
            const auto& seg=swept.segments[j];
            const double dist=path.poses[j].distance;
            // Earliest lower bound on chassis travel to a footprint conflict.
            if(dist>out.obstacleDistance)break;
            double minX=seg.vertices[0].x,maxX=minX,minY=seg.vertices[0].y,maxY=minY;
            for(std::size_t k=1;k<seg.vertexCount;++k){
                minX=std::min(minX,seg.vertices[k].x);maxX=std::max(maxX,seg.vertices[k].x);
                minY=std::min(minY,seg.vertices[k].y);maxY=std::max(maxY,seg.vertices[k].y);
            }
            for(std::size_t i=0;i<scan.obstacleCount;++i){
                const auto& o=scan.obstacles[i];
                if(!std::isfinite(o.minX)||!std::isfinite(o.maxX)||!std::isfinite(o.minY)||!std::isfinite(o.maxY)||
                    o.minX>o.maxX||o.minY>o.maxY)
                    return ForwardHazardChecker::evaluate(query,scan,now);
                if(o.maxX<minX-1e-8||o.minX>maxX+1e-8||o.maxY<minY-1e-8||o.minY>maxY+1e-8)continue;
                const auto hit=ConvexPolygonCollision::check(seg.vertices,seg.vertexCount,o.polygon,o.vertexCount);
                if(!hit.isValid())return ForwardHazardChecker::evaluate(query,scan,now);
                if(hit.intersects() && (dist<out.obstacleDistance ||
                    (dist==out.obstacleDistance && o.id<out.obstacleId))){
                    out.obstacleDistance=dist;out.obstacleId=o.id;out.obstacleIndex=i;
                    out.status=dist<=1e-9?ForwardHazardStatus::InitialStripOverlap:ForwardHazardStatus::ObstacleAhead;
                }
            }
        }
        if(curvedUsed)*curvedUsed=true;
        return out;
    }
};
}
