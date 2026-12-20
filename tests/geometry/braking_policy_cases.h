#pragma once

#include "safety/PredictiveBrakingPolicy.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>

inline bool runBrakingPolicyCases()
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

    ForwardHazardResult forward{};

    forward.status =
        ForwardHazardStatus::NoDetectedObstacle;

    forward.valid = true;
    forward.complete = true;

    forward.assessmentTimestamp = 10.05;
    forward.obstacleTimestamp = 10.0;
    forward.scanSequence = 42;
    forward.lookaheadDistance = 200.0;

    ObservedFreeDistance visibility{};

    visibility.valid = true;
    visibility.complete = true;

    visibility.assessmentTimestamp = 10.05;
    visibility.scanTimestamp = 10.0;
    visibility.scanSequence = 42;
    visibility.distance = 100.0;

    auto evaluate = [&](

        double speed,

        bool latched = false

    ) {

        return PredictiveBrakingPolicy::evaluate(

            speed,

            forward,

            visibility,

            latched,

            10.05
        );
    };

    auto clearObstacle = [&]() {

        forward.status =
            ForwardHazardStatus::NoDetectedObstacle;

        forward.obstacleDistance =
            std::numeric_limits<double>::infinity();

        forward.complete = true;
    };

    auto obstacleAt = [&](double distance) {

        forward.status =

            distance == 0.0

                ? ForwardHazardStatus::InitialStripOverlap

                : ForwardHazardStatus::ObstacleAhead;

        forward.obstacleDistance = distance;
    };

    auto result = evaluate(10.0);

    check(

        result.valid &&

        result.visibilityAvailable &&

        result.status ==
            BrakingPolicyStatus::NoIntervention,

        "Observed free distance permits current speed"
    );

    result = evaluate(30.0);

    check(

        result.speedLimitAvailable &&

        result.speedLimit < 30.0 &&

        result.status ==
            BrakingPolicyStatus::VisibilityLimited,

        "Insufficient braking visibility"
    );

    obstacleAt(90.0);

    result = evaluate(20.0);

    check(

        result.status ==
            BrakingPolicyStatus::NormalBraking,

        "Normal braking threshold"
    );

    obstacleAt(50.0);

    result = evaluate(20.0);

    check(

        result.status ==
            BrakingPolicyStatus::EmergencyBraking,

        "Emergency braking threshold"
    );

    obstacleAt(0.0);

    check(

        evaluate(0.0).status ==
            BrakingPolicyStatus::EmergencyBraking,

        "Initial overlap remains hazardous at zero speed"
    );

    clearObstacle();

    check(

        evaluate(10.0, true).status ==
            BrakingPolicyStatus::EmergencyBraking,

        "Persistent collision latch overrides clear scan"
    );

    visibility.valid = false;

    result = evaluate(10.0);

    check(

        !result.visibilityAvailable &&

        !result.speedLimitAvailable &&

        result.status ==
            BrakingPolicyStatus::Unknown,

        "Empty obstacle list without free-space evidence"
    );

    check(

        evaluate(10.0, true).status ==
            BrakingPolicyStatus::EmergencyBraking,

        "Persistent hazard survives visibility loss"
    );

    obstacleAt(15.0);

    forward.complete = false;

    result = evaluate(20.0);

    check(

        result.obstacleDetected &&

        result.status ==
            BrakingPolicyStatus::EmergencyBraking,

        "Incomplete scan preserves emergency obstacle"
    );

    clearObstacle();

    visibility.valid = true;

    visibility.scanSequence = 99;

    check(

        evaluate(10.0).status ==
            BrakingPolicyStatus::Unknown,

        "Scan sequence synchronization rejection"
    );

    visibility.scanSequence = 42;

    visibility.assessmentTimestamp = 9.5;

    check(

        evaluate(10.0).status ==
            BrakingPolicyStatus::Unknown,

        "Stale visibility rejection"
    );

    visibility.assessmentTimestamp = 10.05;

    forward.obstacleTimestamp = 9.5;

    check(

        evaluate(10.0).status ==
            BrakingPolicyStatus::Unknown,

        "Stale obstacle assessment rejection"
    );

    forward.obstacleTimestamp = 10.0;

    visibility.distance = 250.0;

    check(

        evaluate(10.0).status ==
            BrakingPolicyStatus::Unknown,

        "Visibility beyond geometric query rejection"
    );

    visibility.distance = 0.5;

    result = evaluate(0.0);

    check(

        result.speedLimitAvailable &&

        !result.positiveSpeedFeasible &&

        result.speedLimit == 0.0 &&

        result.status ==
            BrakingPolicyStatus::VisibilityLimited,

        "Insufficient clearance for positive speed"
    );

    visibility.distance = 200.0;

    result = evaluate(10.0);

    const double limit = result.speedLimit;

    const auto atLimit =

        BrakingDistanceModel::estimate(limit);

    const auto aboveLimit =

        BrakingDistanceModel::estimate(limit + 0.01);

    check(

        result.speedLimitAvailable &&

        atLimit.requiredDistance <= 200.0 + 1e-8 &&

        aboveLimit.requiredDistance > 200.0,

        "Numerical speed limit inversion"
    );

    std::printf(

        "200 m theoretical limit: %.6f m/s "
        "(%.3f km/h)\n",

        limit,

        limit * 3.6
    );

    obstacleAt(50.0);

    result = evaluate(5.0);

    check(

        result.speedLimitAvailable &&

        result.availableDistance == 50.0,

        "Nearest obstacle limits available distance"
    );

    clearObstacle();

    forward.lookaheadDistance = 1000.0;

    visibility.distance = 1000.0;

    result = evaluate(20.0);

    check(

        result.speedLimit <= 39.2 + 1e-8,

        "Upper measured braking speed restriction"
    );

    check(

        !evaluate(-1.0).valid,

        "Invalid longitudinal speed rejection"
    );

    check(

        !evaluate(
            std::numeric_limits<double>::quiet_NaN()
        ).valid,

        "Non-finite speed rejection"
    );

    check(

        !evaluate(-1.0, true).valid &&

        evaluate(-1.0, true).status ==
            BrakingPolicyStatus::EmergencyBraking,

        "Invalid input preserves collision latch"
    );

    forward.lookaheadDistance = 200.0;

    visibility.distance = 100.0;

    double previousLimit = 0.0;

    bool monotonic = true;

    for (double distance = 5.0;

         distance <= 200.0;

         distance += 5.0) {

        visibility.distance = distance;

        result = evaluate(10.0);

        monotonic = monotonic &&

            result.speedLimitAvailable &&

            result.speedLimit >= previousLimit;

        previousLimit = result.speedLimit;
    }

    check(

        monotonic,

        "Visibility-speed monotonicity"
    );

    constexpr int iterations = 10000;

    const auto start =
        std::chrono::steady_clock::now();

    double accumulatedSpeed = 0.0;

    for (int i = 0; i < iterations; ++i) {

        visibility.distance =

            50.0 + static_cast<double>(i % 150);

        accumulatedSpeed +=

            evaluate(10.0).speedLimit;
    }

    const auto end =
        std::chrono::steady_clock::now();

    const double processingMs =

        std::chrono::duration<double, std::milli>(
            end - start
        ).count();

    std::printf(
        "\n===== BRAKING POLICY BENCHMARK =====\n"
    );

    std::printf(

        "Iterations: %d\n"
        "Accumulated speed: %.3f\n"
        "Total processing: %.6f ms\n"
        "Average policy evaluation: %.6f ms\n",

        iterations,

        accumulatedSpeed,

        processingMs,

        processingMs / iterations
    );

    std::printf(

        "\nPHASE 64.3.3 BRAKING POLICY VALIDATION %s\n",

        passed ? "PASSED" : "FAILED"
    );

    return passed;
}
