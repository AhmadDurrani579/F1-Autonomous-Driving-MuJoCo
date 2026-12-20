#pragma once
#include "WorldObstacleSnapshot.h"
#include "WorldCorridorSnapshot.h"
#include "MotionSurfaceEvidence.h"
#include "MPCFootprintPrediction.h"
#include "ConvexPolygonCollision.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>

namespace f1 {

enum class MotionAssessment { Unknown, NoPredictedOverlap, PredictedOverlap };
struct MotionCollisionWitness {
    std::uint64_t trackId=0;
    double x=0,y=0,vx=0,vy=0,begin=0,end=0,stationaryError=0,translatedError=0;
};

// LiDAR-only constant-velocity estimate. Cluster IDs are scan-local;
// association uses mutual nearest world-space centres, never IDs.
// Assumptions: small inter-scan translation; bounded acceleration during
// the forecast; no guarantee for unseen/newly occluded obstacles.
class ObstacleMotionTracker {
public:
    struct Track {
        std::uint64_t id = 0;
        double x = 0, y = 0, vx = 0, vy = 0;
        double minX = 0, maxX = 0, minY = 0, maxY = 0;
        double timestamp = 0, anchorX = 0, anchorY = 0, anchorTime = 0;
        double anchorEgoX = 0, anchorEgoY = 0;
        double horizontalSpan = 0, height = 0;
        unsigned observations = 0;
        unsigned motionConfirmations = 0;
        bool moving = false;
        MotionSurface anchorSurface{};
        double stationaryError=0,translatedError=0;
    };

    void reset() noexcept {
        count_ = 0; sequence_ = 0; nextId_ = 0; valid_ = false;
        nonRigidCount_ = egoAmbiguousCount_ = surfaceRejectedCount_ = 0;
    }

    std::size_t count() const noexcept { return count_; }
    const Track& track(std::size_t i) const noexcept { return tracks_[i]; }
    std::size_t movingCount() const noexcept {
        std::size_t n = 0;
        for (std::size_t i = 0; i < count_; ++i) n += tracks_[i].moving;
        return n;
    }

    std::size_t nonRigidCount() const noexcept { return nonRigidCount_; }
    std::size_t egoAmbiguousCount() const noexcept { return egoAmbiguousCount_; }

    std::size_t surfaceRejectedCount() const noexcept { return surfaceRejectedCount_; }
    bool update(const WorldObstacleSnapshot& scan,
                const ObstacleScanPose* pose = nullptr,
                const WorldCorridorSnapshot* mappedRoad = nullptr,
                const MotionSurfaceEvidence* evidence = nullptr) noexcept {
        if (!scan.isCompleteAndFresh(scan.timestamp) ||
            scan.obstacleCount > scan.obstacles.size()) {
            valid_ = false;
            return false;
        }
        if(evidence && !evidence->matches(scan)) { valid_=false; return false; }
        const bool poseValid = pose && pose->isValid() &&
            pose->sequence == scan.scanSequence &&
            std::abs(pose->timestamp - scan.timestamp) <= 1e-9;
        if (pose && !poseValid) { valid_ = false; return false; }
        if (valid_ && scan.scanSequence == sequence_ && scan.timestamp == time_)
            return true;
        if (sequence_ && (scan.timestamp <= time_ || scan.scanSequence <= sequence_))
            reset();
        const bool roadValid = poseValid && mappedRoad && mappedRoad->complete &&
            mappedRoad->isFresh(scan.timestamp) &&
            mappedRoad->scanSequence == scan.scanSequence &&
            std::abs(mappedRoad->timestamp - scan.timestamp) <= 1e-9;
        nonRigidCount_ = egoAmbiguousCount_ = surfaceRejectedCount_ = 0;
        eligible_.fill(false);
        constexpr auto none = WorldObstacleSnapshot::kMaxObstacles;
        bestOld_.fill(none); bestNew_.fill(none);
        oldDistance_.fill(std::numeric_limits<double>::infinity());
        newDistance_.fill(std::numeric_limits<double>::infinity());

        for (std::size_t j = 0; j < scan.obstacleCount; ++j) {
            const auto& o = scan.obstacles[j];
            if (!o.valid || o.scanSequence != scan.scanSequence ||
                o.timestamp != scan.timestamp || !std::isfinite(o.minX) ||
                !std::isfinite(o.maxX) || !std::isfinite(o.minY) ||
                !std::isfinite(o.maxY) || o.maxX < o.minX || o.maxY < o.minY) {
                valid_ = false; return false;
            }
            const double span = horizontalSpan(o);
            const double height = edgeLength(o.worldCorners[0], o.worldCorners[4]);
            // Cluster bounds of a wall/rail are a changing visible window,
            // not a rigid object's position. Keep all such geometry in the
            // original static occupancy checks, but never advect it.
            eligible_[j] = !o.extendedFragment && std::isfinite(span) && std::isfinite(height) &&
                span >= 0.20 && span <= 7.0 && height >= 0.15 &&
                height <= 4.0 && o.pointCount >= 8;
            if (!eligible_[j]) { ++nonRigidCount_; continue; }
            const double x = (o.minX + o.maxX) / 2;
            const double y = (o.minY + o.maxY) / 2;
            for (std::size_t i = 0; i < count_; ++i) {
                const auto& p = tracks_[i];
                const double dt = scan.timestamp - p.timestamp;
                if (dt <= 0 || dt > 0.3) continue;
                // A split, merge or large change of observed extent must
                // start a new track rather than fabricate a velocity.
                if (std::abs(span-p.horizontalSpan) > std::max(0.45,0.35*p.horizontalSpan) ||
                    std::abs(height-p.height) > std::max(0.35,0.45*p.height)) continue;
                const double distance = std::hypot(x - p.x - p.vx * dt,
                                                   y - p.y - p.vy * dt);
                if (distance > 0.6 + 8.0 * dt) continue;
                if (distance < oldDistance_[j]) {
                    oldDistance_[j] = distance; bestOld_[j] = i;
                }
                if (distance < newDistance_[i]) {
                    newDistance_[i] = distance; bestNew_[i] = j;
                }
            }
        }

        std::size_t used = 0;
        for (std::size_t j = 0; j < scan.obstacleCount; ++j) {
            if (!eligible_[j]) continue;
            const auto& o = scan.obstacles[j];
            const double x = (o.minX + o.maxX) / 2;
            const double y = (o.minY + o.maxY) / 2;
            Track t{};
            const auto i = bestOld_[j];
            if (i != none && bestNew_[i] == j) {
                t = tracks_[i];
                ++t.observations;
                const double dt = scan.timestamp - t.anchorTime;
                if (dt >= (evidence ? 0.35 : 0.15) - 1e-9) {
                    const double vx = (x - t.anchorX) / dt;
                    const double vy = (y - t.anchorY) / dt;
                    const double speed = std::hypot(vx, vy);
                    // Reject implausible jumps/splits, not physical motion at
                    // arbitrary speed. Unconfirmed geometry remains static
                    // in the original obstacle checker.
                    // Apparent motion of view-dependent roadside fragments
                    // follows ego displacement. Only suppress that ambiguous
                    // evidence when the mapped road actually excludes the
                    // cluster. A same-speed vehicle ON the road still moves.
                    bool egoAmbiguous = false;
                    if (roadValid && speed >= 0.6) {
                        const double ex = (pose->position[0]-t.anchorEgoX)/dt;
                        const double ey = (pose->position[1]-t.anchorEgoY)/dt;
                        const double egoSpeed = std::hypot(ex,ey);
                        egoAmbiguous = egoSpeed >= 0.6 &&
                            std::hypot(vx-ex,vy-ey) <= std::max(0.55,0.20*egoSpeed) &&
                            outsideMappedRoad(o,*pose,*mappedRoad);
                    }
                    if (egoAmbiguous) ++egoAmbiguousCount_;
                    // Live operation requires measured surface agreement.
                    // Geometry-only input is retained for the original
                    // synthetic unit tests, not used by the live monitor.
                    bool surfaceSupported = !evidence;
                    if(evidence && speed>=0.6 && speed<=20.0 && !egoAmbiguous) {
                        const auto assessment=MotionSurfaceEvidence::assess(
                            t.anchorSurface,evidence->surface(j),vx*dt,vy*dt);
                        t.stationaryError=assessment.stationaryError;
                        t.translatedError=assessment.translatedError;
                        surfaceSupported=assessment.supported;
                        if(!surfaceSupported) ++surfaceRejectedCount_;
                    }
                    if (!egoAmbiguous && surfaceSupported && speed >= 0.6 && speed <= 20.0) {
                        // Two consistent, nonoverlapping displacement windows
                        // reject isolated changes in visible cluster bounds.
                        const bool consistent = t.motionConfirmations > 0 &&
                            std::hypot(t.vx - vx, t.vy - vy) <=
                                std::max(0.8, 0.35 * speed);
                        t.vx = consistent ? 0.5 * (t.vx + vx) : vx;
                        t.vy = consistent ? 0.5 * (t.vy + vy) : vy;
                        t.motionConfirmations = consistent
                            ? std::min(3u, t.motionConfirmations + 1) : 1u;
                        t.moving = t.motionConfirmations >= 2;
                    } else {
                        t.vx = t.vy = 0.0; t.moving = false;
                        t.motionConfirmations = 0;
                    }
                    t.anchorX = x; t.anchorY = y; t.anchorTime = scan.timestamp;
                    if(evidence) t.anchorSurface=evidence->surface(j);
                    if (poseValid) { t.anchorEgoX=pose->position[0]; t.anchorEgoY=pose->position[1]; }
                }
            } else {
                t.id = ++nextId_;
                t.anchorX = x; t.anchorY = y; t.anchorTime = scan.timestamp;
                t.observations = 1;
                if(evidence) t.anchorSurface=evidence->surface(j);
                if (poseValid) { t.anchorEgoX=pose->position[0]; t.anchorEgoY=pose->position[1]; }
            }
            t.x = x; t.y = y; t.timestamp = scan.timestamp;
            t.horizontalSpan = horizontalSpan(o);
            t.height = edgeLength(o.worldCorners[0],o.worldCorners[4]);
            t.minX = o.minX; t.maxX = o.maxX;
            t.minY = o.minY; t.maxY = o.maxY;
            scratch_[used++] = t;
        }
        // Briefly retain unmatched moving tracks through occlusion.
        for (std::size_t i = 0; i < count_; ++i) {
            const auto& p = tracks_[i];
            const auto j = bestNew_[i];
            if (j != none && bestOld_[j] == i) continue;
            if (!p.moving || scan.timestamp - p.timestamp > 0.3) continue;
            if (used == scratch_.size()) { valid_ = false; return false; }
            scratch_[used++] = p;
        }
        tracks_.swap(scratch_);
        count_ = used; sequence_ = scan.scanSequence;
        time_ = scan.timestamp; valid_ = true;
        return true;
    }

    MotionAssessment evaluate(const MPCPredictionSnapshot& prediction,
                              double now, MotionCollisionWitness* witness=nullptr) const noexcept {
        if(witness) *witness={};
        if (!valid_ || !std::isfinite(now) || now < time_ - 1e-9 ||
            now - time_ > 0.15 || !prediction.isFresh(now))
            return MotionAssessment::Unknown;
        if (movingCount() == 0) return MotionAssessment::NoPredictedOverlap;
        MPCFootprintPrediction occupancy;
        if (!occupancy.build(prediction, now)) return MotionAssessment::Unknown;
        for (std::size_t k = 0; k < occupancy.segmentCount; ++k) {
            const auto& seg = occupancy.segments[k];
            const double begin = prediction.timestamp + seg.startTime;
            const double end = prediction.timestamp + seg.endTime;
            if (end < now) continue;
            for (std::size_t i = 0; i < count_; ++i) {
                const auto& t = tracks_[i];
                if (!t.moving) continue;
                const double a = std::max(0.0, begin - t.timestamp);
                const double b = std::max(a, end - t.timestamp);
                // Forecast uncertainty: 25 cm base, 0.5 m/s velocity error,
                // and 1 m/s^2 unmodelled acceleration. Experimental bounds.
                const double margin = 0.25 + 0.5 * b + 0.5 * b * b;
                const double x0 = t.minX + std::min(t.vx*a,t.vx*b) - margin;
                const double x1 = t.maxX + std::max(t.vx*a,t.vx*b) + margin;
                const double y0 = t.minY + std::min(t.vy*a,t.vy*b) - margin;
                const double y1 = t.maxY + std::max(t.vy*a,t.vy*b) + margin;
                const std::array<FootprintPoint,4> box{{
                    {x0,y0},{x1,y0},{x1,y1},{x0,y1}}};
                const auto check = ConvexPolygonCollision::check(
                    seg.vertices, seg.vertexCount, box, box.size());
                if (!check.isValid()) return MotionAssessment::Unknown;
                if (check.intersects()) {
                    if(witness) *witness={t.id,t.x,t.y,t.vx,t.vy,begin,end,
                        t.stationaryError,t.translatedError};
                    return MotionAssessment::PredictedOverlap;
                }
            }
        }
        return MotionAssessment::NoPredictedOverlap;
    }

private:
    static double edgeLength(const ObstaclePoint3D& a,const ObstaclePoint3D& b) noexcept {
        return std::hypot(std::hypot(a.x-b.x,a.y-b.y),a.z-b.z);
    }
    static double horizontalSpan(const WorldObstacleGeometry& o) noexcept {
        return std::max(edgeLength(o.worldCorners[0],o.worldCorners[1]),
                        edgeLength(o.worldCorners[0],o.worldCorners[3]));
    }
    static bool outsideMappedRoad(const WorldObstacleGeometry& o,
                                  const ObstacleScanPose& pose,
                                  const WorldCorridorSnapshot& road) noexcept {
        if (road.vertexCount > road.vertices.size() ||
            road.triangleCount > road.triangles.size() || road.triangleCount == 0)
            return false;
        // Limit suppression to the mapped near field, never the end of the
        // observed strip or unknown far-field road.
        const double cx=(o.minX+o.maxX)/2-pose.position[0];
        const double cy=(o.minY+o.maxY)/2-pose.position[1];
        const double along=cx*pose.rotation[0]+cy*pose.rotation[3];
        if (along < -8.0 || along > 25.0 || std::hypot(cx,cy)>30.0) return false;
        double lo=std::numeric_limits<double>::infinity(),hi=-lo;
        for (std::size_t i=0;i<road.vertexCount;++i) {
            const auto& v=road.vertices[i];
            const double u=(v.x-pose.position[0])*pose.rotation[0]+
                           (v.y-pose.position[1])*pose.rotation[3];
            lo=std::min(lo,u); hi=std::max(hi,u);
        }
        if (along<lo+2.0 || along>hi-2.0) return false;
        for (std::size_t i=0;i<road.triangleCount;++i) {
            const auto& tri=road.triangles[i];
            if (o.maxX<tri.minX || o.minX>tri.maxX ||
                o.maxY<tri.minY || o.minY>tri.maxY) continue;
            std::array<FootprintPoint,3> polygon{};
            for(std::size_t j=0;j<3;++j) {
                if(tri.indices[j]>=road.vertexCount) return false;
                const auto& v=road.vertices[tri.indices[j]];
                polygon[j]={v.x,v.y};
            }
            const auto result=ConvexPolygonCollision::check(
                o.polygon,o.vertexCount,polygon,3);
            if(!result.isValid() || result.intersects()) return false;
        }
        return true;
    }
    static constexpr auto capacity = WorldObstacleSnapshot::kMaxObstacles;
    std::array<Track,capacity> tracks_{}, scratch_{};
    std::array<bool,capacity> eligible_{};
    std::size_t nonRigidCount_=0, egoAmbiguousCount_=0, surfaceRejectedCount_=0;
    std::array<std::size_t,capacity> bestOld_{}, bestNew_{};
    std::array<double,capacity> oldDistance_{}, newDistance_{};
    std::size_t count_ = 0;
    std::uint64_t sequence_ = 0, nextId_ = 0;
    double time_ = 0;
    bool valid_ = false;
};
}
