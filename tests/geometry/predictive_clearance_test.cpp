#include "geometry/PredictiveClearanceChecker.h"
#include "geometry/PredictiveCollisionChecker.h"

#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>

bool near(double a, double b) {

    return std::abs(a - b) < 1e-8;
}

int main() {

    f1::PredictiveClearanceChecker checker;

    f1::PredictiveCollisionChecker collisionChecker;

    f1::WorldObstacleGenerator generator;

    f1::WorldObstacleSnapshot obstacles;

    f1::MPCFootprintPrediction prediction;

    MPCPredictionSnapshot snapshot{};

    snapshot.valid = true;
    snapshot.sequence = 100;
    snapshot.timestamp = 10.0;
    snapshot.dt = 0.1;
    snapshot.stateCount = 11;

    // 30 m/s, one-second MPC horizon.

    for (std::size_t i = 0;
         i < snapshot.stateCount;
         ++i) {

        snapshot.states[i].time = i * 0.1;

        snapshot.states[i].x = i * 3.0;

        snapshot.states[i].vx = 30.0;
    }

    assert(prediction.build(snapshot, 10.0));

    f1::ObstacleScanPose pose;

    pose.valid = true;
    pose.sequence = 42;
    pose.timestamp = 10.0;

    auto reset = [&]() {

        obstacles.clear();

        obstacles.valid = true;
        obstacles.complete = true;

        obstacles.timestamp = 10.0;
        obstacles.scanSequence = 42;
    };

    auto add = [&](

        std::uint32_t id,

        double minX,
        double maxX,

        double minY,
        double maxY

    ) {

        f1::LocalObstacleBounds bounds;

        bounds.id = id;

        bounds.minimum = {
            minX, minY, 0.0
        };

        bounds.maximum = {
            maxX, maxY, 1.0
        };

        bounds.pointCount = 100;

        auto obstacle = generator.generate(

            bounds, pose, 10.0, 42
        );

        assert(obstacle.valid);

        assert(

            obstacles.obstacleCount <
                obstacles.obstacles.size()
        );

        obstacles.obstacles[
            obstacles.obstacleCount++
        ] = obstacle;

        ++obstacles.inputClusterCount;
    };

    // TEST 1: Valid empty snapshot.

    reset();

    auto result = checker.evaluate(

        prediction, obstacles, 10.0
    );

    assert(result.valid);
    assert(result.complete);

    assert(!result.minimumClearance.available);

    assert(std::isinf(
        result.minimumClearance.distance
    ));

    std::cout << "PASS: Empty snapshot semantics\n";

    // TEST 2: Initial and future clearance.

    reset();

    add(1, 40.0, 42.0, -0.5, 0.5);

    result = checker.evaluate(

        prediction, obstacles, 10.0
    );

    assert(result.valid);
    assert(result.complete);

    assert(near(

        result.initialClearance.distance,

        37.15
    ));

    assert(near(

        result.minimumClearance.distance,

        7.15
    ));

    std::cout << "PASS: Initial clearance = "
              << result.initialClearance.distance
              << " m\n";

    std::cout << "PASS: Horizon clearance = "
              << result.minimumClearance.distance
              << " m\n";

    // TEST 3: Roadside clearance.

    reset();

    add(2, 10.0, 20.0, 3.0, 4.0);

    result = checker.evaluate(

        prediction, obstacles, 10.0
    );

    assert(near(

        result.minimumClearance.distance,

        1.8
    ));

    std::cout << "PASS: Roadside clearance = "
              << result.minimumClearance.distance
              << " m\n";

    // TEST 4: Closest obstacle selection.

    reset();

    add(90, 10.0, 20.0, 7.0, 8.0);

    add(42, 10.0, 20.0, 2.0, 3.0);

    result = checker.evaluate(

        prediction, obstacles, 10.0
    );

    assert(result.minimumClearance.obstacleId == 42);

    assert(near(

        result.minimumClearance.distance,

        0.8
    ));

    std::cout << "PASS: Closest obstacle selection\n";

    // TEST 5: Witness point consistency.

    const auto& closest =
        result.minimumClearance;

    assert(closest.witnessPointsValid);

    assert(near(

        std::hypot(

            closest.vehiclePoint.x -
            closest.obstaclePoint.x,

            closest.vehiclePoint.y -
            closest.obstaclePoint.y
        ),

        closest.distance
    ));

    std::cout << "PASS: Clearance witness points\n";

    // TEST 6: Future collision and clearance
    // consistency.

    reset();

    add(42, 17.0, 18.0, -0.5, 0.5);

    result = checker.evaluate(

        prediction, obstacles, 10.0
    );

    const auto collision =
        collisionChecker.evaluate(

            prediction, obstacles, 10.0
        );

    assert(collision.hasCollision());

    assert(result.minimumClearance.available);

    assert(result.minimumClearance.distance == 0.0);

    assert(!result.minimumClearance.witnessPointsValid);

    assert(result.initialClearance.distance > 0.0);

    std::cout << "PASS: Collision-clearance consistency\n";

    // TEST 7: Per-segment clearance.

    reset();

    add(1, 40.0, 42.0, -0.5, 0.5);

    result = checker.evaluate(

        prediction, obstacles, 10.0
    );

    for (std::size_t i = 0;
         i < result.segmentCount;
         ++i) {

        const double expected =

            40.0 -

            (3.0 * (i + 1) + 2.85);

        assert(near(

            result.segmentClearances[i].distance,

            expected
        ));
    }

    std::cout << "PASS: All 10 segment clearances\n";

    // TEST 8: Stale input rejection.

    result = checker.evaluate(

        prediction, obstacles, 10.20
    );

    assert(!result.valid);

    assert(!result.minimumClearance.available);

    std::cout << "PASS: Stale obstacle rejection\n";

    result = checker.evaluate(

        prediction, obstacles, 10.30,

        0.25, 0.50
    );

    assert(!result.valid);

    std::cout << "PASS: Stale prediction rejection\n";

    // TEST 9: Incomplete snapshot.

    reset();

    add(1, 40.0, 42.0, -0.5, 0.5);

    obstacles.complete = false;

    obstacles.rejectedCount = 1;

    ++obstacles.inputClusterCount;

    result = checker.evaluate(

        prediction, obstacles, 10.0
    );

    assert(result.valid);

    assert(!result.complete);

    assert(result.minimumClearance.available);

    std::cout << "PASS: Partial clearance assessment\n";

    // TEST 10: Invalid obstacle rejection.

    reset();

    add(1, 40.0, 42.0, -0.5, 0.5);

    obstacles.obstacles[0].polygon[0].x =

        std::numeric_limits<double>::quiet_NaN();

    result = checker.evaluate(

        prediction, obstacles, 10.0
    );

    assert(result.valid);

    assert(!result.complete);

    assert(!result.minimumClearance.available);

    assert(result.invalidChecks == 1);

    std::cout << "PASS: Invalid obstacle rejection\n";

    // TEST 11: Invalid segment rejection.

    reset();

    auto invalidPrediction = prediction;

    invalidPrediction.segments[0].valid = false;

    result = checker.evaluate(

        invalidPrediction, obstacles, 10.0
    );

    assert(!result.valid);

    std::cout << "PASS: Invalid segment rejection\n";

    // TEST 12: Maximum capacity and pruning.

    reset();

    // Closest obstacle is provided first.

    add(42, 0.0, 30.0, 2.0, 3.0);

    for (std::size_t i = 1;
         i < obstacles.kMaxObstacles;
         ++i) {

        const double x =

            static_cast<double>(i % 40) * 2.0;

        add(

            static_cast<std::uint32_t>(i + 100),

            x, x + 0.5,

            10.0, 10.5
        );
    }

    result = checker.evaluate(

        prediction, obstacles, 10.0
    );

    assert(result.valid);
    assert(result.complete);

    assert(near(

        result.minimumClearance.distance,

        0.8
    ));

    assert(result.minimumClearance.obstacleId == 42);

    assert(result.candidateChecks == 11264);

    assert(

        result.exactChecks +
        result.prunedChecks ==

        result.candidateChecks
    );

    assert(result.prunedChecks > 10000);

    std::cout << "PASS: Maximum capacity AABB pruning\n";

    std::cout << "\n";
    std::cout << "===== CLEARANCE BENCHMARK =====\n";

    std::cout << "Obstacles: "
              << result.obstacleCount << "\n";

    std::cout << "Candidate checks: "
              << result.candidateChecks << "\n";

    std::cout << "Exact distance checks: "
              << result.exactChecks << "\n";

    std::cout << "Pruned checks: "
              << result.prunedChecks << "\n";

    std::cout << "Pruning ratio: "

              << 100.0 *

                 result.prunedChecks /

                 result.candidateChecks

              << "%\n";

    std::cout << "Processing time: "
              << result.processingMs << " ms\n";

    // TEST 13: Exhaustive comparison.
    // Prove pruning preserves every minimum
    // segment clearance.

    for (std::size_t i = 0;
         i < prediction.segmentCount;
         ++i) {

        double exhaustive =
            std::numeric_limits<double>::infinity();

        const auto& segment =
            prediction.segments[i];

        for (std::size_t j = 0;
             j < obstacles.obstacleCount;
             ++j) {

            const auto& obstacle =
                obstacles.obstacles[j];

            const auto distance =

                f1::ConvexPolygonDistance::calculate(

                    segment.vertices,

                    segment.vertexCount,

                    obstacle.polygon,

                    obstacle.vertexCount
                );

            assert(distance.valid);

            exhaustive = std::min(

                exhaustive,

                distance.distance
            );
        }

        assert(near(

            exhaustive,

            result.segmentClearances[i].distance
        ));
    }

    std::cout
        << "PASS: Pruned and exhaustive results match\n";

    // TEST 14: Closest obstacle arrives last.

    std::reverse(

        obstacles.obstacles.begin(),

        obstacles.obstacles.begin() +
            obstacles.obstacleCount
    );

    result = checker.evaluate(

        prediction, obstacles, 10.0
    );

    assert(result.complete);

    assert(near(

        result.minimumClearance.distance,

        0.8
    ));

    assert(result.minimumClearance.obstacleId == 42);

    std::cout
        << "PASS: Obstacle ordering independence\n";

    std::cout
        << "Reverse-order exact checks: "
        << result.exactChecks << "\n";

    std::cout
        << "Reverse-order processing time: "
        << result.processingMs << " ms\n";

    std::cout
        << "\nPHASE 63.5.2 PREDICTIVE CLEARANCE VALIDATION PASSED\n";

    return 0;
}
