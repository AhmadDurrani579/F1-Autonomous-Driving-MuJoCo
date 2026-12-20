#pragma once

#include "geometry/ForwardHazardChecker.h"
#include "models/BrakingDistanceModel.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>

inline bool runForwardHazardCases()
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

    ForwardHazardQuery query{};

    query.front = 2.85;
    query.rear = 2.85;
    query.left = 1.20;
    query.right = 1.20;
    query.lookaheadDistance = 100.0;

    WorldObstacleSnapshot snapshot{};

    snapshot.timestamp = 10.0;
    snapshot.scanSequence = 42;
    snapshot.valid = true;
    snapshot.complete = true;

    auto addBox = [&](

        std::uint32_t id,

        double minX, double maxX,

        double minY, double maxY

    ) {

        auto& obstacle =
            snapshot.obstacles[snapshot.obstacleCount++];

        obstacle = WorldObstacleGeometry{};

        obstacle.id = id;
        obstacle.valid = true;
        obstacle.timestamp = snapshot.timestamp;
        obstacle.scanSequence = snapshot.scanSequence;
        obstacle.vertexCount = 4;
        obstacle.pointCount = 10;

        obstacle.polygon[0] = {minX, minY};
        obstacle.polygon[1] = {maxX, minY};
        obstacle.polygon[2] = {maxX, maxY};
        obstacle.polygon[3] = {minX, maxY};

        obstacle.minX = minX;
        obstacle.maxX = maxX;
        obstacle.minY = minY;
        obstacle.maxY = maxY;

        obstacle.minZ = 0.0;
        obstacle.maxZ = 1.0;

        snapshot.inputClusterCount =
            snapshot.obstacleCount;
    };

    auto evaluate = [&]() {

        return ForwardHazardChecker::evaluate(

            query,

            snapshot,

            10.05
        );
    };

    auto clearObstacles = [&]() {

        snapshot.obstacleCount = 0;
        snapshot.inputClusterCount = 0;
        snapshot.complete = true;
    };

    auto result = evaluate();

    check(
        result.valid &&
        result.complete &&
        result.status ==
            ForwardHazardStatus::NoDetectedObstacle,
        "Empty complete obstacle snapshot"
    );

    addBox(42, 30.0, 32.0, -1.0, 1.0);

    result = evaluate();

    check(
        result.hasObstacle() &&
        near(result.obstacleDistance, 27.15),
        "Forward obstacle clearance from vehicle front"
    );

    check(
        result.obstacleId == 42 &&
        result.scanSequence == 42,
        "Obstacle metadata preservation"
    );

    addBox(7, 15.0, 17.0, -0.5, 0.5);

    result = evaluate();

    check(
        result.obstacleId == 7 &&
        near(result.obstacleDistance, 12.15),
        "Nearest obstacle selection"
    );

    clearObstacles();

    addBox(1, 10.0, 12.0, 2.0, 3.0);

    check(
        !evaluate().hasObstacle(),
        "Roadside obstacle rejection"
    );

    clearObstacles();

    addBox(1, -10.0, -8.0, -1.0, 1.0);

    check(
        !evaluate().hasObstacle(),
        "Rear obstacle rejection"
    );

    clearObstacles();

    addBox(1, -4.0, -2.0, -1.0, 1.0);

    check(
        evaluate().status ==
            ForwardHazardStatus::InitialStripOverlap,
        "Rear footprint overlap preservation"
    );

    clearObstacles();

    addBox(1, 2.0, 4.0, -1.0, 1.0);

    check(
        evaluate().status ==
            ForwardHazardStatus::InitialStripOverlap,
        "Initial forward overlap"
    );

    clearObstacles();

    addBox(1, 10.0, 12.0, 1.2, 2.0);

    check(
        evaluate().hasObstacle(),
        "Lateral boundary contact detection"
    );

    clearObstacles();

    // All vertices are outside the lateral strip,
    // but the polygon crosses the entire corridor.

    addBox(1, 10.0, 12.0, -5.0, 5.0);

    check(
        near(evaluate().obstacleDistance, 7.15),
        "Polygon edge crossing without interior vertices"
    );

    clearObstacles();

    addBox(1, 150.0, 152.0, -1.0, 1.0);

    check(
        !evaluate().hasObstacle(),
        "Lookahead distance limit"
    );

    clearObstacles();

    query.heading = 1.5707963267948966;

    addBox(1, -1.0, 1.0, 20.0, 22.0);

    check(
        near(evaluate().obstacleDistance, 17.15),
        "90-degree heading transformation"
    );

    query.heading = 0.0;

    clearObstacles();

    query.x = 100.0;
    query.y = 200.0;

    addBox(1, 120.0, 122.0, 199.0, 201.0);

    check(
        near(evaluate().obstacleDistance, 17.15),
        "World translation invariance"
    );

    query.x = 0.0;
    query.y = 0.0;

    clearObstacles();

    addBox(1, 20.0, 22.0, -1.0, 1.0);

    check(
        !ForwardHazardChecker::evaluate(
            query, snapshot, 10.3
        ).valid,
        "Stale obstacle snapshot rejection"
    );

    check(
        !ForwardHazardChecker::evaluate(
            query, snapshot, 9.9
        ).valid,
        "Future snapshot rejection"
    );

    snapshot.complete = false;

    check(
        evaluate().hasObstacle() &&
        !evaluate().complete,
        "Incomplete scan preserves detected hazard"
    );

    snapshot.obstacles[0].scanSequence = 99;

    result = evaluate();

    check(
        result.status == ForwardHazardStatus::Unknown &&
        result.invalidObstacles == 1,
        "Obstacle sequence mismatch rejection"
    );

    clearObstacles();

    snapshot.complete = false;

    check(
        evaluate().status == ForwardHazardStatus::Unknown,
        "Incomplete empty scan remains unknown"
    );

    clearObstacles();

    addBox(1, 20.0, 22.0, -1.0, 1.0);

    snapshot.obstacles[0].polygon[0].x =
        std::numeric_limits<double>::quiet_NaN();

    result = evaluate();

    check(
        result.invalidObstacles == 1 &&
        !result.complete,
        "Invalid polygon rejection"
    );

    clearObstacles();

    addBox(1, 50.0, 52.0, -1.0, 1.0);

    const auto braking =
        BrakingDistanceModel::estimate(20.0);

    result = evaluate();

    check(
        result.hasObstacle() &&
        braking.requiredDistance >
            result.obstacleDistance,
        "Hazard beyond MPC horizon inside braking distance"
    );

    clearObstacles();

    for (std::size_t i = 0;

         i < WorldObstacleSnapshot::kMaxObstacles;

         ++i) {

        const double x =
            10.0 + static_cast<double>(i);

        addBox(

            static_cast<std::uint32_t>(i + 1),

            x,

            x + 1.0,

            -0.5,

            0.5
        );
    }

    constexpr int iterations = 100;

    const auto start =
        std::chrono::steady_clock::now();

    std::size_t totalChecks = 0;

    bool benchmarkValid = true;

    for (int i = 0; i < iterations; ++i) {

        result = evaluate();

        totalChecks += result.obstaclesChecked;

        benchmarkValid = benchmarkValid &&

            result.hasObstacle() &&

            near(result.obstacleDistance, 7.15);
    }

    const auto end =
        std::chrono::steady_clock::now();

    const double processingMs =

        std::chrono::duration<double, std::milli>(
            end - start
        ).count();

    check(
        benchmarkValid &&
        result.obstaclesChecked == 1024,
        "Maximum obstacle capacity"
    );

    std::printf(
        "\n===== FORWARD HAZARD BENCHMARK =====\n"
    );

    std::printf(
        "Obstacles: %zu\n"
        "Iterations: %d\n"
        "Total polygon checks: %zu\n"
        "Average processing: %.6f ms\n",

        snapshot.obstacleCount,

        iterations,

        totalChecks,

        processingMs / iterations
    );

    std::printf(
        "\nPHASE 64.3.2 FORWARD HAZARD VALIDATION %s\n",

        passed ? "PASSED" : "FAILED"
    );

    return passed;
}
