#pragma once

#include "TemporalHazardAssessment.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace f1 {

enum class PersistentHazardStatus {

    Unknown,
    NoDetectedOverlap,
    LowClearance,
    CollisionLatched,
    CollisionLatchedUnknown,
    RecoveryPending
};

struct PersistentHazardResult {

    PersistentHazardStatus status =
        PersistentHazardStatus::Unknown;

    bool collisionLatched = false;

    std::size_t clearConfirmations = 0;

    double recoveryDuration = 0.0;
};

class HazardPersistence {

public:

    static constexpr std::size_t
        kRequiredClearConfirmations = 3;

    static constexpr double
        kMinimumRecoveryDuration = 0.20;

    void reset() noexcept
    {
        *this = HazardPersistence{};
    }

    PersistentHazardResult update(
        const TemporalHazardResult& temporal,
        std::uint64_t predictionSequence,
        std::uint64_t scanSequence,
        double assessmentTime,
        double simulationTime
    ) noexcept {

        const bool collisionEvidence =

            temporal.candidateReported ||

            (
                temporal.hasHazard() &&
                temporal.status !=
                    TemporalHazardStatus::LowClearance
            );

        if (collisionEvidence) {
            current_.collisionLatched = true;
        }

        const bool validTime =

            std::isfinite(simulationTime) &&

            std::isfinite(assessmentTime) &&

            assessmentTime <= simulationTime + 1e-9 &&

            simulationTime >= lastSimulationTime_;

        if (!validTime) {

            clearRecovery();

            current_.status =
                current_.collisionLatched

                ? PersistentHazardStatus::CollisionLatchedUnknown

                : PersistentHazardStatus::Unknown;

            return current_;
        }

        lastSimulationTime_ = simulationTime;

        if (collisionEvidence) {

            rememberEvidence(
                predictionSequence,
                scanSequence,
                assessmentTime
            );

            clearRecovery();

            current_.status =

                temporal.fresh &&
                temporal.status != TemporalHazardStatus::Unknown

                ? PersistentHazardStatus::CollisionLatched

                : PersistentHazardStatus::CollisionLatchedUnknown;

            return current_;
        }

        if (temporal.status ==
                TemporalHazardStatus::LowClearance) {

            rememberEvidence(
                predictionSequence,
                scanSequence,
                assessmentTime
            );

            clearRecovery();

            current_.status =
                current_.collisionLatched

                ? PersistentHazardStatus::CollisionLatched

                : PersistentHazardStatus::LowClearance;

            return current_;
        }

        if (!temporal.noDetectedOverlap() ||
            predictionSequence == 0 ||
            scanSequence == 0) {

            rememberEvidence(
                predictionSequence,
                scanSequence,
                assessmentTime
            );

            clearRecovery();

            current_.status =
                current_.collisionLatched

                ? PersistentHazardStatus::CollisionLatchedUnknown

                : PersistentHazardStatus::Unknown;

            return current_;
        }

        if (!current_.collisionLatched) {

            rememberEvidence(
                predictionSequence,
                scanSequence,
                assessmentTime
            );

            current_.status =
                PersistentHazardStatus::NoDetectedOverlap;

            return current_;
        }

        // Recovery requires both source sequences
        // to advance beyond previously accepted evidence.

        const bool independentAssessment =

            predictionSequence >
                lastPredictionSequence_ &&

            scanSequence >
                lastScanSequence_ &&

            assessmentTime >
                lastAssessmentTime_;

        if (independentAssessment) {

            if (current_.clearConfirmations == 0) {

                recoveryStartTime_ = assessmentTime;
            }

            ++current_.clearConfirmations;

            current_.recoveryDuration =
                assessmentTime - recoveryStartTime_;

            rememberEvidence(
                predictionSequence,
                scanSequence,
                assessmentTime
            );
        }

        if (current_.clearConfirmations >=
                kRequiredClearConfirmations &&

            current_.recoveryDuration + 1e-9 >=
                kMinimumRecoveryDuration) {

            current_.collisionLatched = false;

            clearRecovery();

            current_.status =
                PersistentHazardStatus::NoDetectedOverlap;

        } else {

            current_.status =
                PersistentHazardStatus::RecoveryPending;
        }

        return current_;
    }

    const PersistentHazardResult& latest() const noexcept
    {
        return current_;
    }

    static const char* statusName(
        PersistentHazardStatus status
    ) noexcept {

        switch (status) {

            case PersistentHazardStatus::NoDetectedOverlap:
                return "NO_DETECTED_OVERLAP";

            case PersistentHazardStatus::LowClearance:
                return "LOW_CLEARANCE";

            case PersistentHazardStatus::CollisionLatched:
                return "COLLISION_LATCHED";

            case PersistentHazardStatus::CollisionLatchedUnknown:
                return "COLLISION_LATCHED_UNKNOWN";

            case PersistentHazardStatus::RecoveryPending:
                return "RECOVERY_PENDING";

            default:
                return "UNKNOWN";
        }
    }

private:

    void clearRecovery() noexcept
    {
        current_.clearConfirmations = 0;
        current_.recoveryDuration = 0.0;
        recoveryStartTime_ = 0.0;
    }

    void rememberEvidence(
        std::uint64_t predictionSequence,
        std::uint64_t scanSequence,
        double assessmentTime
    ) noexcept {

        lastPredictionSequence_ = std::max(
            lastPredictionSequence_,
            predictionSequence
        );

        lastScanSequence_ = std::max(
            lastScanSequence_,
            scanSequence
        );

        lastAssessmentTime_ = std::max(
            lastAssessmentTime_,
            assessmentTime
        );
    }

    PersistentHazardResult current_{};

    std::uint64_t lastPredictionSequence_ = 0;
    std::uint64_t lastScanSequence_ = 0;

    double lastAssessmentTime_ = -1.0;
    double lastSimulationTime_ = -1.0;

    double recoveryStartTime_ = 0.0;
};

} // namespace f1
