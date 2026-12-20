#pragma once

#include "../geometry/ForwardHazardChecker.h"
#include "../models/BrakingDistanceModel.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace f1 {

enum class BrakingPolicyStatus {

    Unknown,

    NoIntervention,

    VisibilityLimited,

    NormalBraking,

    EmergencyBraking
};

struct ObservedFreeDistance {

    // Contiguous observed free distance measured from
    // the front of the vehicle along the assessed path.

    double distance = 0.0;

    double assessmentTimestamp = 0.0;

    double scanTimestamp = 0.0;

    std::uint64_t scanSequence = 0;

    bool valid = false;

    bool complete = false;
};

struct BrakingPolicyResult {

    BrakingPolicyStatus status =
        BrakingPolicyStatus::Unknown;

    BrakingDistanceResult normal{};

    BrakingDistanceResult emergency{};

    double availableDistance = 0.0;

    double speedLimit = 0.0;

    bool speedLimitAvailable = false;

    bool positiveSpeedFeasible = false;

    bool visibilityAvailable = false;

    bool collisionLatched = false;

    bool obstacleDetected = false;

    bool valid = false;
};

class PredictiveBrakingPolicy {

public:

    static BrakingPolicyResult evaluate(

        double longitudinalSpeed,

        const ForwardHazardResult& forward,

        const ObservedFreeDistance& visibility,

        bool collisionLatched,

        double simulationTime,

        const BrakingDistanceConfig& config = {},

        double maximumAge = 0.15

    ) noexcept {

        BrakingPolicyResult result{};

        result.collisionLatched = collisionLatched;

        // A retained collision hazard must not be
        // cleared by missing perception.

        if (collisionLatched) {

            result.status =
                BrakingPolicyStatus::EmergencyBraking;
        }

        if (!std::isfinite(simulationTime) ||

            !std::isfinite(maximumAge) ||

            maximumAge < 0.0) {

            return result;
        }

        result.normal =

            BrakingDistanceModel::estimate(

                longitudinalSpeed,

                BrakingMode::Normal,

                config
            );

        result.emergency =

            BrakingDistanceModel::estimate(

                longitudinalSpeed,

                BrakingMode::Emergency,

                config
            );

        if (!result.normal.valid ||

            !result.emergency.valid) {

            return result;
        }

        result.valid = true;

        constexpr double tolerance = 1e-9;

        auto fresh = [&](double timestamp) {

            const double age =

                simulationTime - timestamp;

            return

                std::isfinite(age) &&

                age >= -tolerance &&

                age <= maximumAge;
        };

        const bool forwardFresh =

            forward.valid &&

            forward.scanSequence != 0 &&

            fresh(forward.assessmentTimestamp) &&

            fresh(forward.obstacleTimestamp) &&

            forward.obstacleTimestamp <=
                forward.assessmentTimestamp + tolerance &&

            std::isfinite(forward.lookaheadDistance) &&

            forward.lookaheadDistance >= 0.0;

        result.obstacleDetected =

            forwardFresh &&

            forward.hasObstacle() &&

            std::isfinite(forward.obstacleDistance) &&

            forward.obstacleDistance >= 0.0 &&

            forward.obstacleDistance <=
                forward.lookaheadDistance + tolerance;

        // Require synchronized visibility evidence.
        // An empty obstacle list is not free-space proof.

        result.visibilityAvailable =

            forwardFresh &&

            forward.complete &&

            (
                forward.status ==
                    ForwardHazardStatus::NoDetectedObstacle ||

                result.obstacleDetected
            ) &&

            visibility.valid &&

            visibility.complete &&

            visibility.scanSequence ==
                forward.scanSequence &&

            fresh(visibility.scanTimestamp) &&

            fresh(visibility.assessmentTimestamp) &&

            std::abs(

                visibility.scanTimestamp -

                forward.obstacleTimestamp
            ) <= tolerance &&

            std::abs(

                visibility.assessmentTimestamp -

                forward.assessmentTimestamp
            ) <= tolerance &&

            std::isfinite(visibility.distance) &&

            visibility.distance >= 0.0 &&

            visibility.distance <=
                forward.lookaheadDistance + tolerance;

        if (result.visibilityAvailable) {

            result.availableDistance =

                visibility.distance;

            if (result.obstacleDetected) {

                result.availableDistance =

                    std::min(

                        result.availableDistance,

                        forward.obstacleDistance
                    );
            }

            // Restrict brake-application speed to the
            // upper boundary of our measured speed range.

            const double maximumSpeed =

                std::max(

                    0.0,

                    config.maximumMeasuredSpeed -

                    config.maximumApproachAcceleration *
                    config.reactionTime
                );

            const auto stationary =

                BrakingDistanceModel::estimate(

                    0.0,

                    BrakingMode::Emergency,

                    config
                );

            result.speedLimitAvailable =

                stationary.valid;

            if (stationary.valid &&

                stationary.requiredDistance <=
                    result.availableDistance) {

                double lower = 0.0;
                double upper = maximumSpeed;

                // Monotonic numerical inversion of
                // the existing braking distance model.

                for (std::size_t i = 0; i < 48; ++i) {

                    const double middle =

                        lower + 0.5 * (upper - lower);

                    const auto estimate =

                        BrakingDistanceModel::estimate(

                            middle,

                            BrakingMode::Emergency,

                            config
                        );

                    if (estimate.valid &&

                        estimate.requiredDistance <=
                            result.availableDistance) {

                        lower = middle;

                    } else {

                        upper = middle;
                    }
                }

                result.speedLimit = lower;

                result.positiveSpeedFeasible =

                    lower > tolerance;
            }
        }

        // Highest priority: persistent MPC hazard.

        if (collisionLatched) {

            return result;
        }

        // Detected obstacle inside the emergency
        // stopping distance takes precedence even
        // when visibility evidence is incomplete.

        if (result.obstacleDetected &&

            forward.obstacleDistance <=

                result.emergency.requiredDistance) {

            result.status =

                BrakingPolicyStatus::EmergencyBraking;

            return result;
        }

        if (result.obstacleDetected &&

            forward.obstacleDistance <=

                result.normal.requiredDistance) {

            result.status =

                BrakingPolicyStatus::NormalBraking;

            return result;
        }

        if (!result.visibilityAvailable ||

            !result.speedLimitAvailable) {

            result.status =

                BrakingPolicyStatus::Unknown;

            return result;
        }

        if (!result.positiveSpeedFeasible ||

            longitudinalSpeed >

                result.speedLimit + tolerance) {

            result.status =

                BrakingPolicyStatus::VisibilityLimited;

            return result;
        }

        result.status =

            BrakingPolicyStatus::NoIntervention;

        return result;
    }

    static const char* statusName(

        BrakingPolicyStatus status

    ) noexcept {

        switch (status) {

            case BrakingPolicyStatus::NoIntervention:
                return "NO_INTERVENTION";

            case BrakingPolicyStatus::VisibilityLimited:
                return "VISIBILITY_LIMITED";

            case BrakingPolicyStatus::NormalBraking:
                return "NORMAL_BRAKING";

            case BrakingPolicyStatus::EmergencyBraking:
                return "EMERGENCY_BRAKING";

            default:
                return "UNKNOWN";
        }
    }
};

}  // namespace f1
