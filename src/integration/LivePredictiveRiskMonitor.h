#pragma once

#include "../geometry/ForwardHazardChecker.h"
#include "../geometry/TrackForwardHazardChecker.h"
#include "../planning/AdaptiveCruisePolicy.h"
#include "../sensors/ForwardVisibilityEvidence.h"
#include <chrono>
#include "../planning/LocalAvoidanceSession.h"
#include "../geometry/TrackCorridorPrior.h"
#include "../planning/Phase69Config.h"
#include "../planning/TimedAvoidancePreview.h"

#include "../geometry/PCLWorldObstacleAdapter.h"
#include "../geometry/PredictiveRiskAssessment.h"
#include "../geometry/TemporalHazardAssessment.h"
#include "../geometry/HazardPersistence.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdint>
#include <limits>
#include <memory>
#include <new>

namespace f1 {

class LivePredictiveRiskMonitor {

public:

    static bool enabled() noexcept
    {
        static const bool active = []() {
            const char* value =
                std::getenv("F1_PREDICTIVE_RISK");

            return value &&
                std::strcmp(value, "1") == 0;
        }();

        return active;
    }

    void reset() noexcept
    {
        obstacles_.clear();
        corridor_.clear();
        cartesianCorridor_.clear();
        mapCorridor_.clear();
        avoidance_.reset();
        motion_.reset();
        roadMotion_.reset();shadowScan_=0;
        forwardCacheTime_=-1;forwardLoggedScan_=0;
        cruiseVisibility_={};cruiseLogScan_=0;

        lastPredictionSequence_ = 0;
        lastScanSequence_ = 0;
        lastSimulationTime_ = -1.0;

        evaluated_ = false;
        lastReady_ = false;

        latestRisk_ = PredictiveRiskResult{};
        temporalPublished_ = false;

        hazardPersistence_.reset();

        persistencePublished_ = false;

        lastPersistentStatus_ =
            PersistentHazardStatus::Unknown;

        lastPersistentClearCount_ = 0;
        lastTemporalStatus_ =
            TemporalHazardStatus::Unknown;
    }

    void invalidateScan() noexcept
    {
        forwardCacheTime_=-1;
        cruiseVisibility_={};
        obstacles_.clear();
        corridor_.clear();
        cartesianCorridor_.clear();
        mapCorridor_.clear();
    }

    static bool avoidanceEnabled() noexcept {

        const char* value =
            std::getenv("F1_LOCAL_AVOIDANCE");

        return enabled() &&
            value && std::strcmp(value, "1") == 0;
    }

    template<typename Mesh>
    void updateCorridor(
        const Mesh& mesh,
        const ObstacleScanPose& pose,
        double timestamp,
        std::uint64_t sequence,
        bool perceptionValid
    ) noexcept {

        WorldCorridorAdapter{}.build(
            mesh, pose, timestamp, sequence,
            perceptionValid, corridor_
        );
    }

    template<typename Mesh>
    void updateCartesianCorridor(
        const Mesh& mesh,
        const ObstacleScanPose& pose,
        double timestamp,
        std::uint64_t sequence,
        bool perceptionValid
    ) noexcept {

        WorldCorridorAdapter{}.build(
            mesh,
            pose,
            timestamp,
            sequence,
            perceptionValid,
            cartesianCorridor_
        );
    }

    const WorldCorridorSnapshot& cartesianCorridor() const noexcept {
        return cartesianCorridor_;
    }

    const WorldObstacleSnapshot& obstacles() const noexcept {
        return obstacles_;
    }

    static bool mapPriorEnabled() noexcept {

        const char* path =
            std::getenv("F1_AVOIDANCE_TRACK_CORRIDOR");

        return avoidanceEnabled() &&
            path && path[0] != '\0';
    }

    void updateTrackCorridor(
        const ObstacleScanPose& pose,
        double timestamp,
        std::uint64_t sequence
    ) noexcept {

        mapCorridor_.clear();

        if (!mapPriorEnabled() || !pose.isValid()) {
            return;
        }

        try {

            if (!mapLoadAttempted_) {

                mapLoadAttempted_ = true;

                mapLoaded_ = mapPrior_.loadFile(
                    std::getenv("F1_AVOIDANCE_TRACK_CORRIDOR")
                );

                std::printf(
                    "[F1 TRACK CORRIDOR PRIOR] "
                    "mode=STATIC_MAP loaded=%d\n",
                    static_cast<int>(mapLoaded_)
                );
            }

            if (!mapLoaded_) return;

            const bool valid = mapPrior_.build(
                pose.position[0],
                pose.position[1],
                timestamp,
                sequence,
                mapCorridor_,
                Phase68Config::enabled() ? 160.0 : 65.0
            );

            if (!valid) {

                std::printf(
                    "[F1 TRACK CORRIDOR PRIOR] "
                    "t=%.3f valid=0\n",
                    timestamp
                );
            }

        } catch (...) {

            mapCorridor_.clear();

            mapLoaded_ = false;
        }
    }

    TrackCorridorPrior::Alignment roadAlignment(double x,double y) const noexcept {
        if(!Phase68Config::enabled() || !mapPriorEnabled() || !mapLoaded_)
            return {};
        return mapPrior_.alignment(x,y);
    }

    const WorldCorridorSnapshot& corridor() const noexcept {

        return mapPriorEnabled()
            ? mapCorridor_
            : corridor_;
    }

    const WorldCorridorSnapshot* alternateCorridor() const noexcept {

        // Do not allow perception geometry to override
        // mapped road boundaries in map-assisted mode.

        return mapPriorEnabled()
            ? nullptr
            : &cartesianCorridor_;
    }

    LocalAvoidanceSession& avoidanceSession() noexcept {
        return avoidance_;
    }

    template<typename ClusterContainer>
    bool updateObstacles(
        const ClusterContainer& clusters,
        const ObstacleScanPose& pose,
        double timestamp,
        std::uint64_t sequence,
        bool perceptionValid,
        bool clusteringValid
    ) noexcept {

        const bool built = adapter_.build(
            clusters,
            pose,
            timestamp,
            sequence,
            perceptionValid,
            clusteringValid,
            obstacles_
        );
        return built;
    }

    template<class Clusters,class Cloud>
    void updateMotion(const ObstacleScanPose& pose, const Clusters& clusters,
                      const Cloud& cloud) noexcept {
        const auto sequence=pose.sequence;
        const auto timestamp=pose.timestamp;
        if (Phase67Config::enabled()) {
            motionSurface_.build(obstacles_,pose,clusters,cloud);
            motion_.update(obstacles_, &pose, mapPriorEnabled() ? &mapCorridor_ : nullptr,
                           &motionSurface_);
            if(Phase69Config::shadow()) {
                if(!roadMotion_)roadMotion_.reset(new(std::nothrow) PersistentRoadMotionTracker);
                const bool valid=roadMotion_ && roadMotion_->update(obstacles_,mapCorridor_,motionSurface_);
                if(sequence%4==0){
                    std::printf("[F1 PHASE69 TRACKS] t=%.3f scan=%llu tracks=%zu expired=%zu valid=%d\n",
                        timestamp,static_cast<unsigned long long>(sequence),
                        roadMotion_?roadMotion_->count():0,roadMotion_?roadMotion_->expired():0,int(valid));
                    if(valid) for(std::size_t i=0;i<std::min<std::size_t>(roadMotion_->count(),32);++i){
                        const auto& t=roadMotion_->track(i);
                        std::printf("[F1 PHASE69 TRACK] t=%.3f id=%llu state=%s x=%.3f y=%.3f vx=%.3f vy=%.3f points=%zu age=%.3f confirmations=%u\n",
                            timestamp,static_cast<unsigned long long>(t.id),PersistentRoadMotionTracker::name(t.state),
                            t.x,t.y,t.vx,t.vy,t.points,timestamp-t.timestamp,t.confirmations);
                    }
                }
            }
            if (sequence % 10 == 0) {
                std::printf("[F1 MOTION TRACKS] t=%.3f scan=%llu tracks=%zu moving=%zu nonrigid=%zu ego_ambiguous=%zu surface_rejected=%zu\n",
                    timestamp, static_cast<unsigned long long>(sequence),
                    motion_.count(), motion_.movingCount(),
                    motion_.nonRigidCount(), motion_.egoAmbiguousCount(), motion_.surfaceRejectedCount());
                unsigned printed = 0;
                for (std::size_t i=0; i<motion_.count() && printed<4; ++i) {
                    const auto& track = motion_.track(i);
                    if (!track.moving) continue;
                    ++printed;
                    std::printf("[F1 MOTION TRACK] t=%.3f id=%llu x=%.3f y=%.3f vx=%.3f vy=%.3f\n",
                        timestamp, static_cast<unsigned long long>(track.id),
                        track.x, track.y, track.vx, track.vy);
                }
            }
        }
    }

    // Assessment output is telemetry only. Never feeds actuator commands,
    // emergency latch logic, candidate selection, or MPC references.
    void assessPhase69Shadow(double x,double y,double vx,double now) noexcept {
        if(!Phase69Config::shadow() || !roadMotion_ || !avoidance_.tracking() ||
           obstacles_.scanSequence==shadowScan_ || !obstacles_.isCompleteAndFresh(now))return;
        shadowScan_=obstacles_.scanSequence;
        const auto& path=avoidance_.trajectory();
        const auto projected=projectAvoidancePath(path,x,y);
        if(!projected.valid)return;
        const auto result=TimedAvoidancePreview::evaluate(path,projected.progress,
            vx,avoidance_.targetSpeed(),now,*roadMotion_);
        std::printf("[F1 PHASE69 PREVIEW] t=%.3f scan=%llu status=%s horizon=%.3f remaining=%.3f complete=%d track=%llu lower=%.3f upper=%.3f checks=%zu mode=SHADOW\n",
            now,static_cast<unsigned long long>(shadowScan_),TimedAvoidancePreview::name(result.status),
            result.horizon,result.remaining,int(result.pathComplete),
            static_cast<unsigned long long>(result.trackId),result.firstLower,result.firstUpper,result.checked);
    }

    const ObstacleMotionTracker& motionTracker() const noexcept { return motion_; }

    MotionAssessment motionAssessment(const MPCPredictionSnapshot& prediction,
                                      double now, MotionCollisionWitness* witness=nullptr) const noexcept {
        if (!Phase67Config::enabled()) return MotionAssessment::NoPredictedOverlap;
        if (!obstacles_.isCompleteAndFresh(now)) return MotionAssessment::Unknown;
        return motion_.evaluate(prediction, now, witness);
    }

    void evaluate(
        const MPCPredictionSnapshot& prediction,
        double simulationTime
    ) noexcept {

        if (!enabled()) {
            return;
        }

        if (simulationTime < lastSimulationTime_) {
            reset();
        }

        lastSimulationTime_ = simulationTime;

        const bool ready =
            prediction.isFresh(simulationTime) &&
            obstacles_.isFresh(simulationTime);

        // Skip duplicate input combinations.
        // Re-evaluate when freshness changes.

        if (evaluated_ &&
            ready == lastReady_ &&
            prediction.sequence ==
                lastPredictionSequence_ &&
            obstacles_.scanSequence ==
                lastScanSequence_) {

            publishTemporal(simulationTime, false);
            return;
        }

        evaluated_ = true;
        lastReady_ = ready;

        lastPredictionSequence_ =
            prediction.sequence;

        lastScanSequence_ =
            obstacles_.scanSequence;

        const auto result =
            assessment_.evaluate(
                prediction,
                obstacles_,
                simulationTime
            );

        latestRisk_ = result;

        publishTemporal(simulationTime, true);

        // Numerical collision interval telemetry.
        // Obstacle IDs are local to the source LiDAR scan.

        if (result.hasCollisionCandidate()) {

            const auto& collision = result.collisionTime;

            const bool refined =
                result.refinedIntervalAvailable;

            const double lower =
                refined
                    ? collision.lowerTime
                    : collision.coarse.collisionStartTime;

            const double upper =
                refined
                    ? collision.upperTime
                    : collision.coarse.collisionEndTime;

            const auto obstacleId =
                refined
                    ? collision.obstacleId
                    : collision.coarse.firstObstacleId;

            const std::size_t obstacleIndex =
                refined
                    ? collision.obstacleIndex
                    : collision.coarse.firstObstacleIndex;

            publishObstacleGeometry(
                simulationTime,
                prediction.sequence,
                obstacleIndex,
                obstacleId
            );

            const double absoluteLower =
                prediction.timestamp + lower;

            const double absoluteUpper =
                prediction.timestamp + upper;

            std::printf(
                "[F1 PREDICTIVE TTC] "
                "t=%.6f "
                "prediction_seq=%llu "
                "scan_seq=%llu "
                "obstacle_id=%u "
                "ttc_lower=%.6f "
                "ttc_upper=%.6f "
                "collision_time_lower=%.6f "
                "collision_time_upper=%.6f "
                "interval_ms=%.3f "
                "refined=%d "
                "complete=%d\n",

                simulationTime,

                static_cast<unsigned long long>(
                    prediction.sequence),

                static_cast<unsigned long long>(
                    obstacles_.scanSequence),

                static_cast<unsigned int>(
                    obstacleId),

                absoluteLower - simulationTime,
                absoluteUpper - simulationTime,

                absoluteLower,
                absoluteUpper,

                (upper - lower) * 1000.0,

                refined ? 1 : 0,

                result.complete ? 1 : 0
            );
        }

        const double clearance =
            result.clearance.minimumClearance.available

            ? result.clearance.minimumClearance.distance

            : std::numeric_limits<double>::quiet_NaN();

        std::printf(
            "[F1 PREDICTIVE RISK] "
            "t=%.3f "
            "prediction_seq=%llu "
            "scan_seq=%llu "
            "obstacles=%zu "
            "status=%s "
            "clearance=%.4f "
            "collision=%d "
            "refined=%d "
            "consistent=%d "
            "valid=%d "
            "complete=%d "
            "processing_ms=%.3f\n",

            simulationTime,

            static_cast<unsigned long long>(
                prediction.sequence),

            static_cast<unsigned long long>(
                obstacles_.scanSequence),

            obstacles_.obstacleCount,

            statusName(result.status),

            clearance,

            result.hasCollisionCandidate() ? 1 : 0,

            result.refinedIntervalAvailable ? 1 : 0,

            result.geometryConsistent ? 1 : 0,

            result.valid ? 1 : 0,

            result.complete ? 1 : 0,

            result.processingMs
        );
    }

    TemporalHazardResult latestTemporal(
        double simulationTime
    ) const noexcept {

        return temporalAssessment_.evaluate(
            latestRisk_,
            simulationTime
        );
    }

    ForwardHazardResult evaluateForwardHazard(

        const ForwardHazardQuery& query,

        double simulationTime

    ) const noexcept {

        const char* mode=std::getenv("F1_CURVED_FORWARD_HAZARD");
        if(!mode || std::strcmp(mode,"1")!=0 || !Phase68Config::enabled() ||
            !mapPriorEnabled() || !mapLoaded_ || !mapCorridor_.complete ||
            !mapCorridor_.isFresh(simulationTime) ||
            mapCorridor_.scanSequence!=obstacles_.scanSequence ||
            std::abs(mapCorridor_.timestamp-obstacles_.timestamp)>1e-9)
            return ForwardHazardChecker::evaluate(query,obstacles_,simulationTime);
        // Planning and braking query the same scan and pose within one tick.
        if(forwardCacheTime_==simulationTime && forwardCache_.scanSequence==obstacles_.scanSequence &&
            query.x==forwardQuery_.x && query.y==forwardQuery_.y && query.heading==forwardQuery_.heading &&
            query.front==forwardQuery_.front && query.rear==forwardQuery_.rear &&
            query.left==forwardQuery_.left && query.right==forwardQuery_.right &&
            query.lookaheadDistance==forwardQuery_.lookaheadDistance)
            return forwardCache_;
        const auto start=std::chrono::steady_clock::now();
        bool curved=false;
        forwardCache_=TrackForwardHazardChecker::evaluate(query,obstacles_,mapPrior_,simulationTime,&curved);
        forwardQuery_=query;forwardCacheTime_=simulationTime;
        if(forwardLoggedScan_!=obstacles_.scanSequence){
            forwardLoggedScan_=obstacles_.scanSequence;
            const double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
            std::printf("[F1 TRACK FORWARD] t=%.3f scan=%llu curved=%d obstacle=%d distance=%.3f complete=%d processing_ms=%.3f\n",
                simulationTime,static_cast<unsigned long long>(obstacles_.scanSequence),
                int(curved),int(forwardCache_.hasObstacle()),forwardCache_.obstacleDistance,
                int(forwardCache_.complete),ms);
        }
        return forwardCache_;
    }

    void updateCruiseVisibility(const LiDARData& lidar,const LiDARScanPose& pose,
                                std::uint64_t seq) noexcept {
        if(AdaptiveCruisePolicy::enabled() && obstacles_.scanSequence==seq &&
            std::abs(obstacles_.timestamp-lidar.timestamp)<=1e-9)
        {
            cruiseVisibility_=ForwardVisibilityEvidence::build(lidar,pose,seq);
            if(lidar.corridorProbe.requested){
                const auto grid=ForwardVisibilityEvidence::build(lidar,pose,seq,false);
                const auto& p=lidar.corridorProbe;
                std::printf("[F1 CRUISE PROBE] t=%.3f scan=%llu range=%.1f exact=%.3f grid=%.3f valid=%d stop=%d station=%.3f return=%.3f geom=%d route=%d\n",
                    lidar.timestamp,static_cast<unsigned long long>(seq),lidar.forwardMaxRange,
                    cruiseVisibility_.distance,grid.distance,int(cruiseVisibility_.valid),int(p.stop),
                    p.blockedStation,p.returnDistance,p.returnGeom,int(p.routeAligned));
            }
        }
    }

    double adaptiveCruiseLimit(const ForwardHazardQuery& q,const ForwardHazardResult& forward,
                                double vx,double requested,double now,bool manoeuvring) noexcept {
        const double pass=Phase67Config::speedLimit();
        const double fallback=std::min(requested,pass);
        double visible=0,straight=0,limit=fallback;
        if(!manoeuvring && !forward.hasObstacle() && forward.valid && forward.complete &&
            mapLoaded_ && mapPriorEnabled() && mapCorridor_.complete &&
            mapCorridor_.isFresh(now) && mapCorridor_.scanSequence==obstacles_.scanSequence &&
            obstacles_.isCompleteAndFresh(now)){
            visible=cruiseVisibility_.remaining(now,vx,obstacles_.scanSequence);
            if(visible>0){
                const auto* route=std::getenv("F1_ADAPTIVE_ROUTE_PROBE");
                const bool routeRequested=route && std::strcmp(route,"1")==0;
                if(cruiseVisibility_.routeAligned)
                    straight=mapPrior_.gentlePreviewDistance(q.x,q.y,q.heading,258.0);
                else if(!routeRequested)
                    straight=mapPrior_.straightPreviewDistance(q.x,q.y,q.heading,
                        visible>198.0 ? std::min(visible+5.0,258.0) : 198.0);
            }
            limit=AdaptiveCruisePolicy::limit(requested,pass,visible,straight);
        }
        if(cruiseLogScan_!=obstacles_.scanSequence){
            cruiseLogScan_=obstacles_.scanSequence;
            std::printf("[F1 ADAPTIVE CRUISE] t=%.3f scan=%llu requested=%.3f limit=%.3f vx=%.3f observed=%.3f straight=%.3f pass_cap=%.3f manoeuvre=%d obstacle=%d\n",
                now,static_cast<unsigned long long>(obstacles_.scanSequence),requested,limit,vx,visible,straight,pass,
                int(manoeuvring),int(forward.hasObstacle()));
        }
        return limit;
    }

    bool collisionLatched() const noexcept {

        return hazardPersistence_.latest().collisionLatched;
    }

private:

    void publishObstacleGeometry(
        double simulationTime,
        std::uint64_t predictionSequence,
        std::size_t obstacleIndex,
        std::uint32_t obstacleId
    ) const noexcept {

        const bool indexValid =
            obstacles_.valid &&
            obstacleIndex < obstacles_.obstacleCount &&
            obstacleIndex < obstacles_.obstacles.size();

        if (!indexValid) {

            std::printf(
                "[F1 PREDICTED OBSTACLE] "
                "t=%.6f prediction_seq=%llu "
                "scan_seq=%llu obstacle_id=%u "
                "available=0\n",

                simulationTime,

                static_cast<unsigned long long>(
                    predictionSequence),

                static_cast<unsigned long long>(
                    obstacles_.scanSequence),

                static_cast<unsigned int>(obstacleId)
            );

            return;
        }

        const auto& obstacle =
            obstacles_.obstacles[obstacleIndex];

        if (!obstacle.valid ||
            obstacle.id != obstacleId ||
            obstacle.scanSequence !=
                obstacles_.scanSequence ||
            !std::isfinite(obstacle.timestamp) ||
            std::abs(
                obstacle.timestamp - obstacles_.timestamp
            ) > 1e-9 ||
            obstacle.vertexCount < 3 ||
            obstacle.vertexCount >
                obstacle.polygon.size()) {

            std::printf(
                "[F1 PREDICTED OBSTACLE] "
                "t=%.6f prediction_seq=%llu "
                "scan_seq=%llu obstacle_id=%u "
                "available=0\n",

                simulationTime,

                static_cast<unsigned long long>(
                    predictionSequence),

                static_cast<unsigned long long>(
                    obstacles_.scanSequence),

                static_cast<unsigned int>(obstacleId)
            );

            return;
        }

        std::printf(
            "[F1 PREDICTED OBSTACLE] "
            "t=%.6f "
            "prediction_seq=%llu "
            "scan_seq=%llu "
            "scan_t=%.6f "
            "obstacle_id=%u "
            "obstacle_index=%zu "
            "points=%zu "
            "vertices=%zu "
            "min_x=%.6f max_x=%.6f "
            "min_y=%.6f max_y=%.6f "
            "min_z=%.6f max_z=%.6f "
            "available=1 polygon=",

            simulationTime,

            static_cast<unsigned long long>(
                predictionSequence),

            static_cast<unsigned long long>(
                obstacle.scanSequence),

            obstacle.timestamp,

            static_cast<unsigned int>(
                obstacle.id),

            obstacleIndex,
            obstacle.pointCount,
            obstacle.vertexCount,

            obstacle.minX,
            obstacle.maxX,

            obstacle.minY,
            obstacle.maxY,

            obstacle.minZ,
            obstacle.maxZ
        );

        for (std::size_t i = 0;
             i < obstacle.vertexCount;
             ++i) {

            const auto& point = obstacle.polygon[i];

            std::printf(
                "%s%.6f:%.6f",
                i == 0 ? "" : ",",
                point.x,
                point.y
            );
        }

        std::printf("\n");
    }


    void publishTemporal(
        double simulationTime,
        bool force
    ) noexcept {

        const auto temporal =
            latestTemporal(simulationTime);

        const auto persistent =
            hazardPersistence_.update(
                temporal,
                latestRisk_.predictionSequence,
                latestRisk_.obstacleScanSequence,
                latestRisk_.assessmentTimestamp,
                simulationTime
            );

        if (!persistencePublished_ ||

            persistent.status != lastPersistentStatus_ ||

            persistent.clearConfirmations !=
                lastPersistentClearCount_) {

            std::printf(
                "[F1 HAZARD PERSISTENCE] "
                "t=%.6f "
                "assessment_t=%.6f "
                "prediction_seq=%llu "
                "scan_seq=%llu "
                "status=%s "
                "latched=%d "
                "clear_confirmations=%zu "
                "recovery_s=%.6f "
                "fresh=%d "
                "complete=%d\n",

                simulationTime,

                latestRisk_.assessmentTimestamp,

                static_cast<unsigned long long>(
                    latestRisk_.predictionSequence
                ),

                static_cast<unsigned long long>(
                    latestRisk_.obstacleScanSequence
                ),

                HazardPersistence::statusName(
                    persistent.status
                ),

                static_cast<int>(
                    persistent.collisionLatched
                ),

                persistent.clearConfirmations,

                persistent.recoveryDuration,

                static_cast<int>(temporal.fresh),

                static_cast<int>(temporal.complete)
            );

            persistencePublished_ = true;

            lastPersistentStatus_ =
                persistent.status;

            lastPersistentClearCount_ =
                persistent.clearConfirmations;
        }

        if (!force &&
            temporalPublished_ &&
            temporal.status == lastTemporalStatus_) {

            return;
        }

        temporalPublished_ = true;
        lastTemporalStatus_ = temporal.status;

        std::printf(
            "[F1 TEMPORAL HAZARD] "
            "t=%.6f "
            "assessment_t=%.6f "
            "prediction_seq=%llu "
            "scan_seq=%llu "
            "status=%s "
            "ttc_lower=%.6f "
            "ttc_upper=%.6f "
            "interval_available=%d "
            "candidate=%d "
            "hazard=%d "
            "fresh=%d "
            "complete=%d\n",

            simulationTime,

            latestRisk_.assessmentTimestamp,

            static_cast<unsigned long long>(
                latestRisk_.predictionSequence),

            static_cast<unsigned long long>(
                latestRisk_.obstacleScanSequence),

            TemporalHazardAssessment::statusName(
                temporal.status),

            temporal.lowerFromNow,
            temporal.upperFromNow,

            temporal.intervalAvailable ? 1 : 0,
            temporal.candidateReported ? 1 : 0,
            temporal.hasHazard() ? 1 : 0,
            temporal.fresh ? 1 : 0,
            temporal.complete ? 1 : 0
        );
    }


    static const char* statusName(
        PredictiveRiskStatus status
    ) noexcept {

        switch (status) {

            case PredictiveRiskStatus::NoDetectedOverlap:
                return "NO_DETECTED_OVERLAP";

            case PredictiveRiskStatus::LowClearance:
                return "LOW_CLEARANCE";

            case PredictiveRiskStatus::CollisionCandidate:
                return "COLLISION_CANDIDATE";

            case PredictiveRiskStatus::InitialOverlap:
                return "INITIAL_OVERLAP";

            default:
                return "UNKNOWN";
        }
    }

    PCLWorldObstacleAdapter adapter_;

    WorldObstacleSnapshot obstacles_{};
    WorldCorridorSnapshot corridor_{};
    WorldCorridorSnapshot cartesianCorridor_{};

    WorldCorridorSnapshot mapCorridor_{};
    TrackCorridorPrior mapPrior_{};
    ForwardVisibilityEvidence cruiseVisibility_{};
    std::uint64_t cruiseLogScan_=0;
    mutable ForwardHazardQuery forwardQuery_{};
    mutable ForwardHazardResult forwardCache_{};
    mutable double forwardCacheTime_=-1;
    mutable std::uint64_t forwardLoggedScan_=0;

    bool mapLoadAttempted_ = false;
    bool mapLoaded_ = false;
    LocalAvoidanceSession avoidance_{};
    ObstacleMotionTracker motion_{};
    MotionSurfaceEvidence motionSurface_{};
    std::unique_ptr<PersistentRoadMotionTracker> roadMotion_;
    std::uint64_t shadowScan_=0;

    PredictiveRiskAssessment assessment_;

    PredictiveRiskResult latestRisk_{};

    TemporalHazardAssessment temporalAssessment_;

    HazardPersistence hazardPersistence_;

    bool persistencePublished_ = false;

    PersistentHazardStatus lastPersistentStatus_ =
        PersistentHazardStatus::Unknown;

    std::size_t lastPersistentClearCount_ = 0;

    TemporalHazardStatus lastTemporalStatus_ =
        TemporalHazardStatus::Unknown;

    bool temporalPublished_ = false;

    std::uint64_t lastPredictionSequence_ = 0;
    std::uint64_t lastScanSequence_ = 0;

    double lastSimulationTime_ = -1.0;

    bool evaluated_ = false;
    bool lastReady_ = false;
};

}  // namespace f1
