#pragma once

#include "CollisionTimeRefiner.h"
#include "PredictiveClearanceChecker.h"

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace f1 {

enum class PredictiveRiskStatus {

    Unknown,
    NoDetectedOverlap,
    LowClearance,
    CollisionCandidate,
    InitialOverlap
};

struct PredictiveRiskConfig {

    double clearanceWarning = 1.0;

    double timeResolution = 0.001;

    std::size_t maxRefinementChecks = 20000;

    VehicleFootprintDimensions dimensions{};

    bool isValid() const noexcept {

        return

            std::isfinite(clearanceWarning) &&

            clearanceWarning >= 0.0 &&

            std::isfinite(timeResolution) &&

            timeResolution > 0.0 &&

            maxRefinementChecks > 0 &&

            dimensions.isValid();
    }
};

struct PredictiveRiskResult {

    PredictiveRiskStatus status =
        PredictiveRiskStatus::Unknown;

    CollisionTimeResult collisionTime{};

    PredictiveClearanceResult clearance{};

    std::uint64_t predictionSequence = 0;

    std::uint64_t obstacleScanSequence = 0;

    double assessmentTimestamp = 0.0;

    double processingMs = 0.0;

    bool geometryConsistent = false;

    bool refinedIntervalAvailable = false;

    bool refinementUnresolved = false;

    bool coarseCandidateRemoved = false;

    bool valid = false;

    bool complete = false;

    bool hasCollisionCandidate() const noexcept {

        return

            status ==
                PredictiveRiskStatus::InitialOverlap ||

            status ==
                PredictiveRiskStatus::CollisionCandidate;
    }
};

class PredictiveRiskAssessment {

public:

    PredictiveRiskResult evaluate(

        const MPCPredictionSnapshot& snapshot,

        const WorldObstacleSnapshot& obstacles,

        double simulationTime,

        const PredictiveRiskConfig& config = {}

    ) const noexcept {

        PredictiveRiskResult result{};

        result.assessmentTimestamp =
            simulationTime;

        result.predictionSequence =
            snapshot.sequence;

        result.obstacleScanSequence =
            obstacles.scanSequence;

        const auto start =
            std::chrono::steady_clock::now();

        auto finish = [&]() noexcept {

            result.processingMs =
                std::chrono::duration<double, std::milli>(

                    std::chrono::steady_clock::now() -
                    start

                ).count();

            return result;
        };

        if (!config.isValid()) {

            return finish();
        }

        MPCFootprintPrediction occupancy;

        if (!occupancy.build(

                snapshot,

                simulationTime,

                config.dimensions

            )) {

            return finish();
        }

        // CollisionTimeRefiner already performs
        // coarse predictive collision detection.
        //
        // Do not execute a second coarse assessment.

        CollisionTimeRefiner timeRefiner;

        result.collisionTime =
            timeRefiner.evaluate(

                snapshot,

                obstacles,

                simulationTime,

                config.timeResolution,

                config.maxRefinementChecks,

                config.dimensions
            );

        const auto& coarse =
            result.collisionTime.coarse;

        if (!coarse.valid) {

            return finish();
        }

        PredictiveClearanceChecker clearanceChecker;

        result.clearance =
            clearanceChecker.evaluate(

                occupancy,

                obstacles,

                simulationTime
            );

        const bool coarseCollision =
            coarse.hasCollision();

        const bool zeroClearance =

            result.clearance.minimumClearance.available &&

            result.clearance.minimumClearance.distance
                == 0.0;

        result.geometryConsistent =

            result.clearance.valid &&

            coarseCollision == zeroClearance;

        result.refinedIntervalAvailable =

            result.collisionTime.valid &&

            (

                result.collisionTime.status ==
                    CollisionTimeStatus::PotentialInterval ||

                result.collisionTime.status ==
                    CollisionTimeStatus::InitialOverlap

            );

        result.refinementUnresolved =

            coarseCollision &&

            !result.collisionTime.valid;

        result.coarseCandidateRemoved =

            coarseCollision &&

            result.collisionTime.valid &&

            result.collisionTime.status ==
                CollisionTimeStatus::NoCandidate;

        result.valid = true;

        result.complete =

            coarse.complete &&

            result.clearance.valid &&

            result.clearance.complete &&

            result.geometryConsistent;

        // Preserve positive detections even if
        // another assessment is incomplete.

        if (

            coarse.status ==
                PredictiveCollisionStatus::CurrentOverlap ||

            (

                result.clearance.valid &&

                result.clearance.initialClearance.available &&

                result.clearance.initialClearance.distance
                    == 0.0

            )

        ) {

            result.status =
                PredictiveRiskStatus::InitialOverlap;

            return finish();
        }

        // A refined search may eliminate a
        // conservative coarse candidate.
        //
        // Keep the coarse warning in shadow mode
        // and expose the disagreement explicitly.

        if (coarseCollision || zeroClearance) {

            result.status =
                PredictiveRiskStatus::CollisionCandidate;

            return finish();
        }

        if (!result.complete) {

            result.status =
                PredictiveRiskStatus::Unknown;

            return finish();
        }

        const auto& minimum =
            result.clearance.minimumClearance;

        if (minimum.available) {

            if (minimum.distance <=
                config.clearanceWarning) {

                result.status =
                    PredictiveRiskStatus::LowClearance;

            } else {

                result.status =
                    PredictiveRiskStatus::NoDetectedOverlap;
            }

        } else if (obstacles.obstacleCount == 0) {

            result.status =
                PredictiveRiskStatus::NoDetectedOverlap;

        } else {

            result.status =
                PredictiveRiskStatus::Unknown;

            result.complete = false;
        }

        return finish();
    }
};

}  // namespace f1
