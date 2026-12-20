#pragma once

#include "LocalAvoidanceValidator.h"
#include "LocalAvoidancePathUtils.h"
#include "Phase67Config.h"
#include "Phase68Config.h"
#include "Phase68SpeedPolicy.h"
#include "SpeedAdaptiveAvoidance.h"
#include "../geometry/ObstacleMotionTracker.h"
#include "../geometry/ForwardHazardChecker.h"
#include "../geometry/TrackCorridorPrior.h"

#include <cstdio>

namespace f1 {

enum class AvoidancePhase {
    Idle,
    Tracking,
    Handover,
    Completed,
    Aborted
};

struct AvoidanceSelection {

    AvoidancePathRequest request{};
    LocalAvoidanceTrajectory trajectory{};
    LocalAvoidanceValidationResult validation{};

    int side = 0;
    bool valid = false;
};

class LocalAvoidanceSession {

public:

    static constexpr double kMaximumTargetSpeed = 5.0;

    static constexpr double kCorridorLookahead = 16.0;
    static constexpr double kCandidateClearance = 0.50;
    static constexpr double kExecutionClearance = 0.25;

    static AvoidanceSelection select(
        const AvoidancePathRequest& base,
        const WorldObstacleSnapshot& obstacles,
        const WorldCorridorSnapshot& corridor,
        double now,
        const WorldCorridorSnapshot* alternateCorridor = nullptr,
        double lookahead = kCorridorLookahead,
        double targetSpeed = kMaximumTargetSpeed,
        const ObstacleMotionTracker* motion = nullptr,
        double initialSpeed = 5.0
    ) noexcept {

        AvoidanceSelection best{};

        for (const int side : {1, -1}) {

            auto request = base;

            request.lateralOffset =
                side * std::abs(base.lateralOffset);

            const auto validation =
                LocalAvoidanceValidator::evaluate(
                    request,
                    obstacles,
                    corridor,
                    now,
                    kCandidateClearance,
                    VehicleFootprintDimensions{},
                    0,
                    lookahead,
                    alternateCorridor
                );

            std::printf(
                "[F1 AVOIDANCE CANDIDATE] t=%.3f "
                "side=%s status=%d clearance=%.3f "
                "segments=%zu valid=%d\n",
                now,
                side > 0 ? "LEFT" : "RIGHT",
                static_cast<int>(validation.status),
                validation.minimumClearance,
                validation.checkedSegments,
                static_cast<int>(validation.valid)
            );

            if (!validation.valid) continue;

            const auto trajectory =
                LocalAvoidanceTrajectoryGenerator::generate(
                    request
                );

            if (!trajectory.valid) continue;
            if (motion) {
                MPCPredictionSnapshot preview{};
                preview.valid = true;
                preview.sequence = 1;
                preview.timestamp = now;
                preview.dt = 0.1;
                preview.stateCount = 16; // 1.5 s physical-time preview
                double progress = 0.0;
                double speed = std::max(0.0, initialSpeed);
                for (std::size_t i = 0; i < preview.stateCount; ++i) {
                    const auto point = sampleAvoidancePath(trajectory, progress);
                    auto& state = preview.states[i];
                    state.time = i * preview.dt;
                    state.x = point.x; state.y = point.y;
                    state.heading = point.heading; state.vx = speed;
                    const double next = std::clamp(targetSpeed,
                        std::max(0.0, speed - 2.0 * preview.dt),
                        speed + 2.0 * preview.dt);
                    progress += 0.5 * (speed + next) * preview.dt;
                    speed = next;
                }
                if (motion->evaluate(preview, now) != MotionAssessment::NoPredictedOverlap) {
                    std::printf("[F1 AVOIDANCE MOTION REJECT] t=%.3f side=%d\n", now, side);
                    continue;
                }
            }

            const bool better = !best.valid ||

                validation.minimumClearance >
                    best.validation.minimumClearance + 1e-6 ||

                (
                    std::abs(
                        validation.minimumClearance -
                        best.validation.minimumClearance
                    ) <= 1e-6 &&

                    trajectory.conservativeSteeringBound <
                        best.trajectory.conservativeSteeringBound
                );

            if (better) {

                best.request = request;
                best.trajectory = trajectory;
                best.trajectory.targetSpeed = targetSpeed;
                best.validation = validation;
                best.side = side;
                best.valid = true;
            }
        }

        return best;
    }

    void reset() noexcept {
        *this = LocalAvoidanceSession{};
    }

    bool tracking() const noexcept {
        return phase_ == AvoidancePhase::Tracking;
    }

    bool executing() const noexcept {
        return tracking() ||
            phase_ == AvoidancePhase::Handover;
    }

    double targetSpeed() const noexcept { return selected_.trajectory.targetSpeed; }

    bool recovering() const noexcept {
        return Phase68Config::enabled() && phase_ == AvoidancePhase::Completed;
    }

    bool joiningRacingLine() const noexcept {
        return mappedHandover_ &&
            (phase_ == AvoidancePhase::Handover || recovering());
    }

    bool aborted() const noexcept {
        return phase_ == AvoidancePhase::Aborted;
    }

    const LocalAvoidanceTrajectory& trajectory() const noexcept {
        return selected_.trajectory;
    }

    void abort(double now, const char* reason) noexcept {

        if (aborted()) return;

        phase_ = AvoidancePhase::Aborted;

        std::printf(
            "[F1 AVOIDANCE] t=%.3f status=ABORTED reason=%s\n",
            now, reason
        );
    }

    void prepare(
        double x, double y, double heading, double vx,
        const ForwardHazardResult& forward,
        const WorldObstacleSnapshot& obstacles,
        const WorldCorridorSnapshot& corridor,
        bool controllerReady,
        bool brakingLatched,
        bool collisionLatched,
        double now,
        const WorldCorridorSnapshot* alternateCorridor = nullptr,
        const ObstacleMotionTracker* motion = nullptr,
        TrackCorridorPrior::Alignment road = {},
        double yawRate = 0.0
    ) noexcept {

        if (aborted()) return;
        const bool adaptive = Phase67Config::enabled();
        const bool mapped=Phase68Config::enabled() && road.valid;
        if (phase_ == AvoidancePhase::Completed) {
            if (!adaptive) return;
            // Never clear a brake or collision latch here. Require three
            // distinct fresh scans following successful nominal handover.
            if (!controllerReady || brakingLatched || collisionLatched ||
                !obstacles.isCompleteAndFresh(now) ||
                !corridor.complete || !corridor.isFresh(now) ||
                corridor.scanSequence != obstacles.scanSequence ||
                std::abs(corridor.timestamp - obstacles.timestamp) > 1e-9) {
                rearmCount_ = 0;
                return;
            }
            // Do not seed another long straight tangent during the nominal
            // MPC's short handover transient. The caller caps speed here.
            if ((mappedHandover_ && !mapped) ||
                (mapped && (!std::isfinite(yawRate) ||
                std::abs(yawRate)>0.05 || std::abs(road.lateral)>0.30 ||
                std::abs(std::remainder(heading-road.heading,6.283185307179586))>0.015))) {
                rearmCount_=0;
                rearmScan_=obstacles.scanSequence;
                return;
            }
            if (obstacles.scanSequence > rearmScan_) {
                rearmScan_ = obstacles.scanSequence;
                ++rearmCount_;
            }
            if (rearmCount_ < 3 || now - completionTime_ < 0.2) return;
            phase_ = AvoidancePhase::Idle;
            mappedHandover_ = false;
            selected_ = {};
            rearmed_=true;
            progress_ = trackingError_ = 0;
            checkedPrediction_ = predictionScan_ = checkedScan_ = attemptedScan_ = 0;
            std::printf("[F1 AVOIDANCE] t=%.3f status=REARMED\n", now);
        }

        if (executing()) {

            if (!controllerReady ||
                brakingLatched ||
                collisionLatched ||
                !std::isfinite(vx) ||
                vx > executionSpeedLimit_ ||
                !obstacles.isCompleteAndFresh(now) ||
                !corridor.complete ||
                !corridor.isFresh(now)) {

                abort(now, "EXECUTION_INPUT_INVALID");
                return;
            }

            const auto projection =
                projectAvoidancePath(selected_.trajectory, x, y);

            if (!projection.valid || projection.distance > 0.45) {
                abort(now, "TRACKING_ERROR");
                return;
            }

            const auto reference = sampleAvoidancePath(
                selected_.trajectory,
                projection.progress
            );

            if (std::abs(std::remainder(
                    heading - reference.heading,
                    6.28318530717958647692
                )) > 0.25) {

                abort(now, "HEADING_ERROR");
                return;
            }

            progress_ = projection.progress;

            trackingError_ = projection.distance;

            // Check the actual remaining manoeuvre, not a fictitious
            // tangent past the endpoint. The independent MPC prediction
            // check below the controller update still covers actual future
            // motion, including the nominal-line handover.
            if (obstacles.scanSequence != checkedScan_) {

                // Keep the larger planning reserve for candidate admission.
                // At execution retain the hard MPC clearance plus the
                // current cross-track error and validator interpolation margin.
                const double requiredClearance = adaptive
                    ? kExecutionClearance + trackingError_
                    : kCandidateClearance;

                const auto validation =
                    LocalAvoidanceValidator::evaluate(
                        selected_.request,
                        obstacles,
                        corridor,
                        now,
                        requiredClearance,
                        VehicleFootprintDimensions{},
                        projection.segment,
                        corridorLookahead_,
                        alternateCorridor,
                        adaptive ? AvoidanceValidationExtent::ActualPath
                                 : AvoidanceValidationExtent::ExtendedLookahead
                    );

                if (!validation.valid) {
                    std::printf(
                        "[F1 AVOIDANCE REVALIDATION REJECT] "
                        "t=%.3f scan=%llu reason=%s progress=%.3f "
                        "remaining=%.3f first_point=%zu chunk=%zu "
                        "obstacle_id=%u obstacle_index=%zu "
                        "clearance=%.3f required=%.3f inflation=%.3f\n",
                        now, static_cast<unsigned long long>(obstacles.scanSequence),
                        avoidanceValidationStatusName(validation.status),
                        progress_, selected_.trajectory.pathLength - progress_,
                        projection.segment, validation.rejectedChunkStart,
                        static_cast<unsigned>(validation.rejectedObstacleId),
                        validation.rejectedObstacleIndex,
                        validation.minimumClearance, requiredClearance,
                        validation.interpolationMargin
                    );
                    if (validation.rejectedObstacleIndex < obstacles.obstacleCount &&
                        validation.rejectedObstacleIndex < obstacles.obstacles.size()) {
                        const auto& o=obstacles.obstacles[validation.rejectedObstacleIndex];
                        std::printf("[F1 AVOIDANCE REJECT WITNESS] t=%.3f scan=%llu id=%u points=%zu extended=%d bounds=(%.3f,%.3f,%.3f):(%.3f,%.3f,%.3f)\n",
                            now,static_cast<unsigned long long>(o.scanSequence),
                            static_cast<unsigned>(o.id),o.pointCount,int(o.extendedFragment),
                            o.minX,o.minY,o.minZ,o.maxX,o.maxY,o.maxZ);
                    }
                    abort(now, "REMAINING_PATH_INVALID");
                    return;
                }

                checkedScan_ = obstacles.scanSequence;
            }

            return;
        }

        // Do not release an existing braking latch.
        // Plan while moving, before braking becomes necessary.

        const double target = adaptive ? Phase67Config::speedLimit() : kMaximumTargetSpeed;
        const bool repeatedMapped=mapped && rearmed_;
        const double geometrySpeed=repeatedMapped
            ? std::max(vx,std::clamp(target*(2.0/3.0),5.0,10.0))+.5
            : std::max(vx,target)+(Phase68Config::enabled()?.5:0.0);
        const auto envelope = SpeedAdaptiveAvoidance::envelope(geometrySpeed);
        if (!controllerReady ||
            brakingLatched ||
            collisionLatched ||
            !std::isfinite(vx) ||
            vx < 0.5 || vx > target + 0.5 ||
            !forward.hasObstacle() ||
            !forward.complete ||
            !std::isfinite(forward.obstacleDistance) ||
            !envelope.valid ||
            forward.obstacleDistance < (adaptive ? envelope.minimumDistance : 14.0) ||
            forward.obstacleDistance > (adaptive ? envelope.maximumDistance : 22.0) ||
            !obstacles.isCompleteAndFresh(now) ||
            !corridor.complete ||
            !corridor.isFresh(now) ||
            obstacles.scanSequence == attemptedScan_) {

            return;
        }

        if(repeatedMapped && (std::abs(road.lateral)>.30 ||
            !std::isfinite(yawRate) || std::abs(yawRate)>.05 ||
            std::abs(std::remainder(heading-road.heading,6.283185307179586))>.015))
            return;
        attemptedScan_ = obstacles.scanSequence;
        const bool forwardMode = Phase68Config::enabled();
        const double passSpeed = forwardMode
            ? Phase68SpeedPolicy::manoeuvreSpeed(target, vx, forward.obstacleDistance)
            : target;
        if (!(passSpeed > 0.0)) return;

        AvoidancePathRequest request{};

        request.x = x;
        request.y = y;
        request.heading = heading;

        request.lateralOffset = 3.2;
        request.entryLength = 14.0;
        request.returnLength = 14.0;

        request.passingLength = std::max(
            8.0,
            forward.obstacleDistance + 2.85 + 6.0 -
                request.entryLength
        );

        if (adaptive) {
            request = SpeedAdaptiveAvoidance::request(
                x, y, repeatedMapped ? road.heading : heading,
                forward.obstacleDistance, envelope, forwardMode);
        }
        corridorLookahead_ = adaptive ? envelope.corridorLookahead : kCorridorLookahead;
        selected_ = select(
            request, obstacles, corridor, now,
            alternateCorridor,
            mapped ? std::numeric_limits<double>::infinity() : corridorLookahead_,
            passSpeed, adaptive ? motion : nullptr, vx
        );

        if (!selected_.valid) return;
        if(mapped) std::printf("[F1 AVOIDANCE MAP ADMISSION] t=%.3f full=%d heading=%.6f road_heading=%.6f lateral=%.3f repeated=%d\n",
            now,int(selected_.validation.corridorFullyValidated),heading,road.heading,road.lateral,int(repeatedMapped));

        // The original full-speed geometry and lateral-acceleration
        // bound remain in force whilst the optimized MPC slows the car.
        executionSpeedLimit_ = forwardMode
            ? envelope.speed : target + 1.5;
        if (forwardMode) {
            std::printf("[F1 PHASE68 SPEED] t=%.3f approach=%.3f gap=%.3f cruise=%.3f pass=%.3f geometry_speed=%.3f straight_lead=%.3f entry=%.3f\n",
                now, vx, forward.obstacleDistance, target, passSpeed, envelope.speed,
                request.approachLength, request.entryLength);
        }
        phase_ = AvoidancePhase::Tracking;
        checkedScan_ = obstacles.scanSequence;

        std::printf(
            "[F1 AVOIDANCE] t=%.3f status=TRACKING "
            "side=%s length=%.3f clearance=%.3f\n",
            now,
            selected_.side > 0 ? "LEFT" : "RIGHT",
            selected_.trajectory.pathLength,
            selected_.validation.minimumClearance
        );
    }

    bool readyForHandover() const noexcept {

        return tracking() &&
            selected_.trajectory.pathLength - progress_ <= 0.8;
    }

    // A mapped, fully validated pass can capture the nominal racing line
    // within the same one-metre envelope used by mapped forward preview.
    // Do not widen the legacy gate or bypass predicted occupancy checks.
    static bool canCaptureRacingLine(
        double error, TrackCorridorPrior::Alignment road,
        double heading, bool mappedPathValidated
    ) noexcept {
        return mappedPathValidated && road.valid &&
            std::isfinite(error) && error >= 0.0 && error < 1.0 &&
            std::isfinite(road.lateral) && std::abs(road.lateral) < 1.0 &&
            std::abs(error - std::abs(road.lateral)) <= 0.05 &&
            std::isfinite(heading) && std::isfinite(road.heading) &&
            std::abs(std::remainder(heading-road.heading,6.283185307179586)) <= 0.05;
    }

    void beginHandover(double now, double racingLineError,
        TrackCorridorPrior::Alignment road = {},
        double heading = std::numeric_limits<double>::quiet_NaN()) noexcept {

        if (!readyForHandover()) return;
        mappedHandover_ = Phase68Config::enabled() &&
            canCaptureRacingLine(racingLineError, road, heading,
                                 selected_.validation.corridorFullyValidated);
        if (!std::isfinite(racingLineError) || racingLineError < 0.0 ||
            (racingLineError > 0.50 && !mappedHandover_)) {
            std::printf("[F1 AVOIDANCE REJOIN REJECT] t=%.3f line_error=%.6f mapped=%d lateral=%.6f heading_error=%.6f\n",
                        now,racingLineError,int(road.valid),road.lateral,
                        std::remainder(heading-road.heading,6.283185307179586));
            abort(now, "RACING_LINE_ALIGNMENT");
            return;
        }

        phase_ = AvoidancePhase::Handover;
        checkedPrediction_ = 0;
        std::printf("[F1 AVOIDANCE] t=%.3f status=HANDOVER line_error=%.3f capture=%d\n",
                    now,racingLineError,int(mappedHandover_));
    }

    void validateControl(
        const MPCPredictionSnapshot& prediction,
        const WorldObstacleSnapshot& obstacles,
        const WorldCorridorSnapshot& corridor,
        bool controlValid,
        double now,
        const WorldCorridorSnapshot* alternateCorridor = nullptr
    ) noexcept {

        if (!executing()) return;

        if (!controlValid ||
            !prediction.isFresh(now) ||
            !obstacles.isCompleteAndFresh(now) ||
            !corridor.complete ||
            !corridor.isFresh(now) ||
            corridor.scanSequence != obstacles.scanSequence ||
            std::abs(corridor.timestamp - obstacles.timestamp) > 1e-9) {

            abort(now, "PREDICTION_OR_SCAN_INVALID");
            return;
        }

        if (prediction.sequence == checkedPrediction_ &&
            obstacles.scanSequence == predictionScan_) {
            return;
        }

        MPCFootprintPrediction occupancy;

        if (!occupancy.build(prediction, now)) {
            abort(now, "PREDICTED_OCCUPANCY_INVALID");
            return;
        }

        const auto collision =
            PredictiveCollisionChecker{}.evaluate(
                occupancy, obstacles, now
            );

        if (!collision.valid ||
            !collision.complete ||
            collision.hasCollision() ||
            collision.status !=
                PredictiveCollisionStatus::NoDetectedOverlap) {

            abort(now, "PREDICTED_COLLISION");
            return;
        }

        const auto clearance =
            PredictiveClearanceChecker{}.evaluate(
                occupancy, obstacles, now
            );

        if (!clearance.valid ||
            (obstacles.obstacleCount > 0 &&
             (
                 !clearance.minimumClearance.available ||
                 !std::isfinite(clearance.minimumClearance.distance) ||
                 clearance.minimumClearance.distance < kExecutionClearance
             ))) {

            abort(now, "PREDICTED_CLEARANCE");
            return;
        }

        if (!MultiSourceCorridorChecker::covers(
                prediction,
                corridor,
                alternateCorridor,
                now
            )) {

            abort(now, "PREDICTED_CORRIDOR");
            return;
        }

        checkedPrediction_ = prediction.sequence;
        predictionScan_ = obstacles.scanSequence;

        std::printf(
            "[F1 AVOIDANCE TRACKING] t=%.3f "
            "progress=%.3f length=%.3f error=%.3f "
            "prediction_seq=%llu clearance=%.3f\n",
            now,
            progress_,
            selected_.trajectory.pathLength,
            trackingError_,
            static_cast<unsigned long long>(prediction.sequence),
            clearance.minimumClearance.distance
        );

        if (phase_ == AvoidancePhase::Handover) {

            phase_ = AvoidancePhase::Completed;
            completionTime_ = now;
            rearmScan_ = obstacles.scanSequence;
            rearmCount_ = 0;

            std::printf(
                "[F1 AVOIDANCE] t=%.3f status=COMPLETED\n",
                now
            );
        }
    }

private:

    AvoidancePhase phase_ = AvoidancePhase::Idle;

    AvoidanceSelection selected_{};

    std::uint64_t attemptedScan_ = 0;
    std::uint64_t checkedScan_ = 0;
    std::uint64_t checkedPrediction_ = 0;
    std::uint64_t predictionScan_ = 0;

    double corridorLookahead_ = kCorridorLookahead;
    std::uint64_t rearmScan_ = 0;
    unsigned rearmCount_ = 0;
    bool rearmed_ = false;
    bool mappedHandover_ = false;
    double completionTime_ = 0.0;
    double progress_ = 0.0;
    double trackingError_ = 0.0;
    double executionSpeedLimit_ = kMaximumTargetSpeed + 1.5;
};

} // namespace f1
