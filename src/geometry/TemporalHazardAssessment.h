#pragma once

#include "PredictiveRiskAssessment.h"

#include <cmath>
#include <limits>

namespace f1 {

enum class TemporalHazardStatus {

    Unknown,
    NoDetectedOverlap,
    LowClearance,
    FutureCollision,
    CollisionWindowActive,
    ElapsedCollisionCandidate,
    InitialOverlap,
    UnresolvedCollision
};

struct TemporalHazardResult {

    TemporalHazardStatus status =
        TemporalHazardStatus::Unknown;

    double lowerFromNow =
        std::numeric_limits<double>::quiet_NaN();

    double upperFromNow =
        std::numeric_limits<double>::quiet_NaN();

    bool intervalAvailable = false;
    bool refined = false;
    bool fresh = false;
    bool complete = false;
    bool candidateReported = false;

    bool hasHazard() const noexcept
    {
        switch (status) {

            case TemporalHazardStatus::LowClearance:
            case TemporalHazardStatus::FutureCollision:
            case TemporalHazardStatus::CollisionWindowActive:
            case TemporalHazardStatus::ElapsedCollisionCandidate:
            case TemporalHazardStatus::InitialOverlap:
            case TemporalHazardStatus::UnresolvedCollision:

                return true;

            default:

                return false;
        }
    }

    bool noDetectedOverlap() const noexcept
    {
        return
            status ==
                TemporalHazardStatus::NoDetectedOverlap &&
            fresh &&
            complete;
    }
};

class TemporalHazardAssessment {

public:

    TemporalHazardResult evaluate(
        const PredictiveRiskResult& risk,
        double simulationTime,
        double maxPredictionAge = 0.25,
        double maxObstacleAge = 0.15
    ) const noexcept {

        TemporalHazardResult result{};

        result.candidateReported =
            risk.hasCollisionCandidate();

        result.complete = risk.complete;

        const auto& coarse =
            risk.collisionTime.coarse;

        if (!std::isfinite(simulationTime) ||
            !std::isfinite(risk.assessmentTimestamp) ||
            simulationTime + 1e-9 <
                risk.assessmentTimestamp ||

            !std::isfinite(maxPredictionAge) ||
            !std::isfinite(maxObstacleAge) ||
            maxPredictionAge < 0.0 ||
            maxObstacleAge < 0.0) {

            return result;
        }

        if (!coarse.valid) {

            if (result.candidateReported) {
                result.status =
                    TemporalHazardStatus::UnresolvedCollision;
            }

            return result;
        }

        result.fresh =

            isFresh(
                coarse.predictionTimestamp,
                simulationTime,
                maxPredictionAge
            ) &&

            isFresh(
                coarse.obstacleTimestamp,
                simulationTime,
                maxObstacleAge
            );

        if (!result.fresh) {
            return result;
        }

        // Preserve positive collision evidence even
        // when the complete assessment is uncertain.

        if (result.candidateReported) {

            if (!risk.valid ||
                !risk.geometryConsistent) {

                result.status =
                    TemporalHazardStatus::UnresolvedCollision;

                return result;
            }

            if (risk.status ==
                    PredictiveRiskStatus::InitialOverlap) {

                result.status =
                    TemporalHazardStatus::InitialOverlap;

                return result;
            }

            result.refined =

                risk.refinedIntervalAvailable &&

                risk.collisionTime.valid;

            if (!result.refined &&
                !coarse.hasCollision()) {

                result.status =
                    TemporalHazardStatus::UnresolvedCollision;

                return result;
            }

            const double lower =
                result.refined

                ? risk.collisionTime.lowerTime

                : coarse.collisionStartTime;

            const double upper =
                result.refined

                ? risk.collisionTime.upperTime

                : coarse.collisionEndTime;

            if (!std::isfinite(lower) ||
                !std::isfinite(upper) ||
                lower < 0.0 ||
                upper < lower) {

                result.status =
                    TemporalHazardStatus::UnresolvedCollision;

                return result;
            }

            result.lowerFromNow =
                coarse.predictionTimestamp +
                lower - simulationTime;

            result.upperFromNow =
                coarse.predictionTimestamp +
                upper - simulationTime;

            if (!std::isfinite(result.lowerFromNow) ||
                !std::isfinite(result.upperFromNow)) {

                result.status =
                    TemporalHazardStatus::UnresolvedCollision;

                return result;
            }

            result.intervalAvailable = true;

            constexpr double epsilon = 1e-9;

            if (result.upperFromNow < -epsilon) {

                result.status =
                    TemporalHazardStatus::ElapsedCollisionCandidate;

            } else if (result.lowerFromNow <= epsilon) {

                result.status =
                    TemporalHazardStatus::CollisionWindowActive;

            } else {

                result.status =
                    TemporalHazardStatus::FutureCollision;
            }

            return result;
        }

        if (!risk.valid ||
            !risk.complete ||
            !risk.geometryConsistent) {

            return result;
        }

        if (risk.status ==
                PredictiveRiskStatus::LowClearance) {

            result.status =
                TemporalHazardStatus::LowClearance;

        } else if (risk.status ==
                       PredictiveRiskStatus::NoDetectedOverlap) {

            result.status =
                TemporalHazardStatus::NoDetectedOverlap;
        }

        return result;
    }

    static const char* statusName(
        TemporalHazardStatus status
    ) noexcept {

        switch (status) {

            case TemporalHazardStatus::NoDetectedOverlap:
                return "NO_DETECTED_OVERLAP";

            case TemporalHazardStatus::LowClearance:
                return "LOW_CLEARANCE";

            case TemporalHazardStatus::FutureCollision:
                return "FUTURE_COLLISION";

            case TemporalHazardStatus::CollisionWindowActive:
                return "COLLISION_WINDOW_ACTIVE";

            case TemporalHazardStatus::ElapsedCollisionCandidate:
                return "ELAPSED_COLLISION_CANDIDATE";

            case TemporalHazardStatus::InitialOverlap:
                return "INITIAL_OVERLAP";

            case TemporalHazardStatus::UnresolvedCollision:
                return "UNRESOLVED_COLLISION";

            default:
                return "UNKNOWN";
        }
    }

private:

    static bool isFresh(
        double timestamp,
        double now,
        double maxAge
    ) noexcept {

        const double age = now - timestamp;

        return
            std::isfinite(age) &&
            age >= -1e-9 &&
            age <= maxAge;
    }
};

} // namespace f1
