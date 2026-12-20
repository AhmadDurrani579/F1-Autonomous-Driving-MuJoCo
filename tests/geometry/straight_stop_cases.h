#pragma once

#include "safety/StraightLineStopSupervisor.h"

#include <cmath>
#include <cstdio>

inline bool runStraightStopCases()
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

    StraightLineStopSupervisor supervisor;

    ForwardHazardResult forward{};

    forward.valid = true;
    forward.complete = true;

    forward.status =
        ForwardHazardStatus::NoDetectedObstacle;

    forward.assessmentTimestamp = 10.05;
    forward.obstacleTimestamp = 10.0;
    forward.scanSequence = 42;
    forward.lookaheadDistance = 50.0;

    auto result = supervisor.update(

        5.846488,

        420.0,

        forward,

        false,

        10.05
    );

    check(

        !result.latched &&

        result.requestedTorque == 420.0,

        "Nominal command preserved before hazard"
    );

    forward.status =
        ForwardHazardStatus::ObstacleAhead;

    forward.obstacleDistance = 14.503018;

    result = supervisor.update(
        5.846488, 420.0, forward, false, 10.05
    );

    check(

        result.latched &&

        !result.emergency &&

        result.requestedTorque == -280.0,

        "Validated Monza braking trigger"
    );

    forward.obstacleDistance = 5.0;

    result = supervisor.update(
        5.846488, 420.0, forward, false, 10.05
    );

    check(

        result.emergency &&

        result.requestedTorque == -500.0,

        "Emergency braking escalation"
    );

    forward.valid = false;

    result = supervisor.update(
        3.0, 140.0, forward, false, 10.05
    );

    check(

        result.latched &&

        result.emergency &&

        result.requestedTorque == -500.0,

        "Brake latch survives loss of perception"
    );

    result = supervisor.update(
        0.1, 140.0, forward, false, 10.05
    );

    check(

        std::abs(
            result.requestedTorque + 100.0
        ) < 1e-8,

        "Low-speed braking torque taper"
    );

    result = supervisor.update(
        0.0, 140.0, forward, false, 10.05
    );

    check(

        result.latched &&

        result.stopped &&

        result.requestedTorque == 0.0,

        "Startup acceleration suppressed at standstill"
    );

    result = supervisor.update(
        -0.001, 140.0, forward, false, 10.05
    );

    check(

        result.requestedTorque == 0.0,

        "No reverse-driving torque at standstill"
    );

    supervisor.reset();

    result = supervisor.update(
        0.0, 140.0, forward, false, 10.05
    );

    check(

        !result.latched &&

        result.requestedTorque == 140.0,

        "Explicit supervisor reset"
    );

    std::printf(

        "\nSTRAIGHT STOP SUPERVISOR VALIDATION %s\n",

        passed ? "PASSED" : "FAILED"
    );

    return passed;
}
