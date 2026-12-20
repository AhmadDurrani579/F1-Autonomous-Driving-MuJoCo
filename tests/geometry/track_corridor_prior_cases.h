#pragma once

#include "../../src/geometry/TrackCorridorPrior.h"
#include "../../src/geometry/PredictiveCorridorChecker.h"

#include <cstdio>
#include <sstream>

inline bool runTrackCorridorPriorCases() {

    std::stringstream csv;

    csv << "s_m,x_m,y_m,z_m,heading_rad,"
           "curvature_radpm,width_right_m,width_left_m\n";

    for (int i = 0; i <= 120; ++i) {

        csv << i << "," << i
            << ",0,0,0,0,4,4\n";
    }

    f1::TrackCorridorPrior prior;

    if (!prior.load(csv)) {

        std::printf("FAIL: Track prior loading\n");
        return false;
    }

    std::printf("PASS: Track prior loading\n");

    f1::WorldCorridorSnapshot corridor;

    if (!prior.build(25.0, 0.0, 10.0, 1, corridor)) {

        std::printf("FAIL: Local mapped corridor\n");
        return false;
    }

    std::printf("PASS: Local mapped corridor\n");

    MPCPredictionSnapshot prediction{};

    prediction.valid = true;
    prediction.timestamp = 10.0;
    prediction.sequence = 1;
    prediction.stateCount = 2;
    prediction.dt = 0.1;

    prediction.states[0].x = 25.0;
    prediction.states[1].x = 26.0;
    prediction.states[1].time = 0.1;

    f1::PredictiveCorridorChecker checker;

    auto result = checker.evaluate(
        prediction, corridor, 10.0
    );

    if (result.status !=
        f1::PredictiveCorridorStatus::FullyContained) {

        std::printf("FAIL: Mapped road containment\n");
        return false;
    }

    std::printf("PASS: Mapped road containment\n");

    prediction.states[0].y = 3.5;
    prediction.states[1].y = 3.5;

    result = checker.evaluate(
        prediction, corridor, 10.0
    );

    if (result.status ==
        f1::PredictiveCorridorStatus::FullyContained) {

        std::printf("FAIL: Mapped boundary rejection\n");
        return false;
    }

    std::printf("PASS: Mapped boundary rejection\n");

    return true;
}
