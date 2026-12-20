#pragma once

#include <cmath>

namespace f1 {

enum class BrakingMode {

    Normal,

    Emergency
};

struct BrakingDistanceConfig {

    // Derived conservatively from Phase 64.2
    // straight-line braking measurements.

    double normalDeceleration = 1.8;

    double emergencyDeceleration = 3.2;

    double reactionTime = 0.200;

    double maximumApproachAcceleration = 4.0;

    double clearanceMargin = 1.0;

    double minimumMeasuredSpeed = 5.0;

    double maximumMeasuredSpeed = 40.0;

    bool isValid() const noexcept {

        return

            std::isfinite(normalDeceleration) &&

            std::isfinite(emergencyDeceleration) &&

            std::isfinite(reactionTime) &&

            std::isfinite(maximumApproachAcceleration) &&

            std::isfinite(clearanceMargin) &&

            std::isfinite(minimumMeasuredSpeed) &&

            std::isfinite(maximumMeasuredSpeed) &&

            normalDeceleration > 0.0 &&

            emergencyDeceleration >= normalDeceleration &&

            reactionTime >= 0.0 &&

            maximumApproachAcceleration >= 0.0 &&

            clearanceMargin >= 0.0 &&

            minimumMeasuredSpeed >= 0.0 &&

            maximumMeasuredSpeed >= minimumMeasuredSpeed;
    }
};

struct BrakingDistanceResult {

    BrakingMode mode = BrakingMode::Emergency;

    double initialSpeed = 0.0;

    double speedAtBrakeApplication = 0.0;

    double assumedDeceleration = 0.0;

    double reactionDistance = 0.0;

    double brakingDistance = 0.0;

    double stoppingDistance = 0.0;

    double requiredDistance = 0.0;

    double brakingTime = 0.0;

    double totalStoppingTime = 0.0;

    bool withinMeasuredSpeedRange = false;

    bool valid = false;
};

class BrakingDistanceModel {

public:

    static BrakingDistanceResult estimate(
        double longitudinalSpeed,

        BrakingMode mode = BrakingMode::Emergency,

        const BrakingDistanceConfig& config = {}
    ) noexcept {

        BrakingDistanceResult result{};

        result.mode = mode;

        if (!config.isValid() ||

            !std::isfinite(longitudinalSpeed) ||

            longitudinalSpeed < 0.0 ||

            (mode != BrakingMode::Normal &&
             mode != BrakingMode::Emergency)) {

            return result;
        }

        const double deceleration =

            mode == BrakingMode::Emergency

                ? config.emergencyDeceleration

                : config.normalDeceleration;

        const double reactionTime =
            config.reactionTime;

        const double approachAcceleration =
            config.maximumApproachAcceleration;

        result.initialSpeed =
            longitudinalSpeed;

        result.assumedDeceleration =
            deceleration;

        // Account for possible continued acceleration
        // before braking becomes effective.

        result.speedAtBrakeApplication =

            longitudinalSpeed +

            approachAcceleration * reactionTime;

        result.reactionDistance =

            longitudinalSpeed * reactionTime +

            0.5 * approachAcceleration *
            reactionTime * reactionTime;

        const double brakingSpeed =
            result.speedAtBrakeApplication;

        result.brakingDistance =

            brakingSpeed * brakingSpeed /

            (2.0 * deceleration);

        result.brakingTime =

            brakingSpeed / deceleration;

        result.stoppingDistance =

            result.reactionDistance +

            result.brakingDistance;

        result.requiredDistance =

            result.stoppingDistance +

            config.clearanceMargin;

        result.totalStoppingTime =

            reactionTime + result.brakingTime;

        // Distinguish measured speed coverage
        // from extrapolated model estimates.

        result.withinMeasuredSpeedRange =

            brakingSpeed >= config.minimumMeasuredSpeed &&

            brakingSpeed <= config.maximumMeasuredSpeed;

        result.valid =

            std::isfinite(result.speedAtBrakeApplication) &&

            std::isfinite(result.reactionDistance) &&

            std::isfinite(result.brakingDistance) &&

            std::isfinite(result.brakingTime) &&

            std::isfinite(result.stoppingDistance) &&

            std::isfinite(result.requiredDistance) &&

            std::isfinite(result.totalStoppingTime);

        return result;
    }
};

}  // namespace f1
