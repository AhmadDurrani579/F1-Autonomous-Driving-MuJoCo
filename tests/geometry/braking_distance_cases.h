#pragma once

#include "models/BrakingDistanceModel.h"

#include <cmath>
#include <cstdio>
#include <limits>

inline bool runBrakingDistanceCases()
{
    using namespace f1;

    bool passed = true;

    auto check = [&](bool condition, const char* name) {

        std::printf(
            "%s: %s\n",
            condition ? "PASS" : "FAIL",
            name
        );

        passed = passed && condition;
    };

    auto near = [](double a, double b) {

        return std::abs(a - b) < 1e-8;
    };

    BrakingDistanceConfig ideal{};

    ideal.reactionTime = 0.0;
    ideal.maximumApproachAcceleration = 0.0;
    ideal.clearanceMargin = 0.0;

    ideal.normalDeceleration = 2.0;
    ideal.emergencyDeceleration = 4.0;

    const auto analytical =
        BrakingDistanceModel::estimate(
            20.0,
            BrakingMode::Emergency,
            ideal
        );

    check(
        analytical.valid &&
        near(analytical.brakingDistance, 50.0),
        "Analytical braking distance"
    );

    check(
        near(analytical.brakingTime, 5.0),
        "Analytical braking time"
    );

    const auto zero =
        BrakingDistanceModel::estimate(
            0.0,
            BrakingMode::Emergency,
            ideal
        );

    check(
        zero.valid &&
        near(zero.stoppingDistance, 0.0),
        "Zero speed without reaction acceleration"
    );

    const auto normal =
        BrakingDistanceModel::estimate(
            20.0,
            BrakingMode::Normal
        );

    const auto emergency =
        BrakingDistanceModel::estimate(
            20.0,
            BrakingMode::Emergency
        );

    check(
        normal.valid &&
        emergency.valid &&
        emergency.requiredDistance < normal.requiredDistance,
        "Emergency braking distance reduction"
    );

    check(
        near(emergency.speedAtBrakeApplication, 20.8),
        "Reaction acceleration compensation"
    );

    check(
        near(emergency.reactionDistance, 4.08),
        "Reaction distance"
    );

    check(
        near(emergency.requiredDistance, 72.68),
        "Complete stopping distance and margin"
    );

    check(
        near(emergency.totalStoppingTime, 6.7),
        "Total stopping time"
    );

    struct Measurement {

        double speed;
        double normalDistance;
        double emergencyDistance;
    };

    // Actual Phase 64.2 MuJoCo measurements.

    constexpr Measurement measurements[] = {

        { 5.0,   6.171,   3.464 },

        {10.0,  24.560,  13.830 },

        {15.0,  54.922,  31.017 },

        {20.0,  97.027,  54.951 },

        {30.0, 215.583, 122.770 },

        {40.0, 378.518, 216.715 }
    };

    BrakingDistanceConfig conservative{};

    conservative.reactionTime = 0.0;
    conservative.maximumApproachAcceleration = 0.0;
    conservative.clearanceMargin = 0.0;

    bool measuredCoverage = true;

    bool monotonicallyIncreasing = true;

    double previousNormal = 0.0;
    double previousEmergency = 0.0;

    std::printf(
        "\n===== MEASURED BRAKING ENVELOPE =====\n"
    );

    for (const auto& measurement : measurements) {

        const auto n =
            BrakingDistanceModel::estimate(
                measurement.speed,
                BrakingMode::Normal,
                conservative
            );

        const auto e =
            BrakingDistanceModel::estimate(
                measurement.speed,
                BrakingMode::Emergency,
                conservative
            );

        measuredCoverage = measuredCoverage &&

            n.valid && e.valid &&

            n.withinMeasuredSpeedRange &&

            e.withinMeasuredSpeedRange &&

            n.brakingDistance >=
                measurement.normalDistance &&

            e.brakingDistance >=
                measurement.emergencyDistance;

        monotonicallyIncreasing =
            monotonicallyIncreasing &&

            n.brakingDistance > previousNormal &&

            e.brakingDistance > previousEmergency;

        previousNormal = n.brakingDistance;

        previousEmergency = e.brakingDistance;

        std::printf(
            "speed=%.1f "
            "normal_measured=%.3f "
            "normal_estimate=%.3f "
            "emergency_measured=%.3f "
            "emergency_estimate=%.3f\n",

            measurement.speed,

            measurement.normalDistance,

            n.brakingDistance,

            measurement.emergencyDistance,

            e.brakingDistance
        );
    }

    check(
        measuredCoverage,
        "All 12 measured braking distances bounded"
    );

    check(
        monotonicallyIncreasing,
        "Speed-dependent distance monotonicity"
    );

    const auto highSpeed =
        BrakingDistanceModel::estimate(50.0);

    check(
        highSpeed.valid &&
        !highSpeed.withinMeasuredSpeedRange,
        "High-speed extrapolation identified"
    );

    const auto lowSpeed =
        BrakingDistanceModel::estimate(1.0);

    check(
        lowSpeed.valid &&
        !lowSpeed.withinMeasuredSpeedRange,
        "Low-speed extrapolation identified"
    );

    const auto upperBoundary =
        BrakingDistanceModel::estimate(40.0);

    check(
        upperBoundary.valid &&
        !upperBoundary.withinMeasuredSpeedRange,
        "Reaction acceleration exceeds measured range"
    );

    check(
        !BrakingDistanceModel::estimate(-1.0).valid,
        "Negative speed rejection"
    );

    check(
        !BrakingDistanceModel::estimate(
            std::numeric_limits<double>::quiet_NaN()
        ).valid,
        "Non-finite speed rejection"
    );

    check(
        !BrakingDistanceModel::estimate(
            std::numeric_limits<double>::max()
        ).valid,
        "Numerical overflow rejection"
    );

    auto invalid = conservative;

    invalid.emergencyDeceleration = 0.0;

    check(
        !BrakingDistanceModel::estimate(
            20.0,
            BrakingMode::Emergency,
            invalid
        ).valid,
        "Invalid deceleration rejection"
    );

    invalid = conservative;

    invalid.reactionTime = -1.0;

    check(
        !BrakingDistanceModel::estimate(
            20.0,
            BrakingMode::Emergency,
            invalid
        ).valid,
        "Invalid reaction time rejection"
    );

    invalid = conservative;

    invalid.clearanceMargin = -1.0;

    check(
        !BrakingDistanceModel::estimate(
            20.0,
            BrakingMode::Emergency,
            invalid
        ).valid,
        "Invalid clearance margin rejection"
    );

    std::printf(
        "\nPHASE 64.3.1 BRAKING DISTANCE VALIDATION %s\n",
        passed ? "PASSED" : "FAILED"
    );

    return passed;
}
