#pragma once

#include "../../src/geometry/MultiSourceCorridorChecker.h"

#include <cstdio>
#include <vector>

inline bool runMultiSourceCorridorCases() {

    struct Vertex {
        double x, y, z, confidence;
    };

    struct Mesh {

        struct Statistics {
            bool valid = true;
        } statistics;

        std::vector<Vertex> vertices;
        std::vector<unsigned int> indices;
    };

    const auto makeCorridor = [](
        double minX, double maxX
    ) {

        Mesh mesh;

        mesh.vertices = {
            {minX, -5.0, 0.0, 1.0},
            {maxX, -5.0, 0.0, 1.0},
            {maxX,  5.0, 0.0, 1.0},
            {minX,  5.0, 0.0, 1.0}
        };

        mesh.indices = {0, 1, 2, 0, 2, 3};

        f1::ObstacleScanPose pose{};

        pose.valid = true;
        pose.timestamp = 10.0;
        pose.sequence = 1;

        f1::WorldCorridorSnapshot result{};

        f1::WorldCorridorAdapter{}.build(
            mesh, pose, 10.0, 1, true, result
        );

        return result;
    };

    auto primary = makeCorridor(1.0, 12.0);
    auto alternate = makeCorridor(-4.0, 7.0);

    if (!primary.valid || !alternate.valid) {
        std::printf("FAIL: Test corridor construction\n");
        return false;
    }

    MPCPredictionSnapshot prediction{};

    prediction.valid = true;
    prediction.timestamp = 10.0;
    prediction.sequence = 1;
    prediction.dt = 0.1;
    prediction.stateCount = 3;

    for (std::size_t i = 0; i < 3; ++i) {

        prediction.states[i].x =
            static_cast<double>(i) * 4.0;

        prediction.states[i].time =
            static_cast<double>(i) * 0.1;
    }

    auto check = [](bool condition, const char* name) {

        std::printf(
            "%s: %s\n",
            condition ? "PASS" : "FAIL",
            name
        );

        return condition;
    };

    bool passed = true;

    passed &= check(

        !f1::MultiSourceCorridorChecker::covers(
            prediction, primary, nullptr, 10.0
        ),

        "Forward-only corridor rejection"
    );

    passed &= check(

        !f1::MultiSourceCorridorChecker::covers(
            prediction, alternate, nullptr, 10.0
        ),

        "Near-only corridor rejection"
    );

    passed &= check(

        f1::MultiSourceCorridorChecker::covers(
            prediction, primary, &alternate, 10.0
        ),

        "Complementary corridor containment"
    );

    auto gap = makeCorridor(3.0, 12.0);

    passed &= check(

        !f1::MultiSourceCorridorChecker::covers(
            prediction, gap, &alternate, 10.0
        ),

        "Insufficient overlap rejection"
    );

    auto longPrimary = makeCorridor(5.0, 20.0);
    auto longAlternate = makeCorridor(-4.0, 11.0);

    MPCPredictionSnapshot longPrediction = prediction;

    longPrediction.stateCount =
        MPCPredictionSnapshot::kMaxHorizon + 1;

    for (std::size_t i = 0;
         i < longPrediction.stateCount;
         ++i) {

        longPrediction.states[i].x =
            static_cast<double>(i) * 0.25;

        longPrediction.states[i].time =
            static_cast<double>(i) * 0.1;
    }

    passed &= check(

        f1::MultiSourceCorridorChecker::covers(
            longPrediction,
            longPrimary,
            &longAlternate,
            10.0
        ),

        "Maximum horizon complementary containment"
    );

    auto longGap = makeCorridor(5.5, 20.0);

    passed &= check(

        !f1::MultiSourceCorridorChecker::covers(
            longPrediction,
            longGap,
            &longAlternate,
            10.0
        ),

        "Maximum horizon coverage gap rejection"
    );

    alternate.scanSequence = 2;

    passed &= check(

        !f1::MultiSourceCorridorChecker::covers(
            prediction, primary, &alternate, 10.0
        ),

        "Different scan sequence rejection"
    );

    alternate.scanSequence = 1;
    alternate.timestamp = 9.0;

    passed &= check(

        !f1::MultiSourceCorridorChecker::covers(
            prediction, primary, &alternate, 10.0
        ),

        "Stale alternate corridor rejection"
    );

    return passed;
}
