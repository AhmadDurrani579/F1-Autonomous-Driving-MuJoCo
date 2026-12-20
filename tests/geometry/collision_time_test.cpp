#include "geometry/CollisionTimeRefiner.h"

#include <cassert>
#include <cmath>
#include <iomanip>
#include <iostream>

using Status = f1::CollisionTimeStatus;

int main() {

    f1::CollisionTimeRefiner refiner;

    f1::WorldObstacleGenerator generator;

    f1::WorldObstacleSnapshot obstacles;

    MPCPredictionSnapshot snapshot{};

    snapshot.valid = true;
    snapshot.timestamp = 10.0;
    snapshot.sequence = 100;
    snapshot.dt = 0.1;
    snapshot.stateCount = 11;

    for (std::size_t i = 0;
         i < snapshot.stateCount;
         ++i) {

        snapshot.states[i].time = i * 0.1;

        snapshot.states[i].x = i * 3.0;

        snapshot.states[i].vx = 30.0;
    }

    f1::ObstacleScanPose pose;

    pose.valid = true;
    pose.timestamp = 10.0;
    pose.sequence = 42;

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

        const auto obstacle =
            generator.generate(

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

    auto containsTime = [](

        const f1::CollisionTimeResult& result,

        double expected

    ) {

        return

            expected >= result.lowerTime - 1e-8 &&

            expected <= result.upperTime + 1e-8;
    };

    // TEST 1: Analytical straight-line collision.

    reset();

    add(42, 17.0, 18.0, -0.5, 0.5);

    auto result = refiner.evaluate(

        snapshot, obstacles, 10.0
    );

    const double analytical =

        (17.0 - 2.85) / 30.0;

    assert(result.valid);

    assert(result.status ==
        Status::PotentialInterval);

    assert(result.obstacleId == 42);

    assert(result.segmentIndex == 4);

    assert(containsTime(result, analytical));

    assert(result.resolution <= 0.001);

    std::cout << std::fixed
              << std::setprecision(9);

    std::cout
        << "PASS: Analytical collision time contained\n";

    std::cout << "  Analytical time: "
              << analytical << " s\n";

    std::cout << "  Refined lower:   "
              << result.lowerTime << " s\n";

    std::cout << "  Refined upper:   "
              << result.upperTime << " s\n";

    std::cout << "  Resolution:      "
              << result.resolution * 1000.0
              << " ms\n";

    std::cout << "  Processing:      "
              << result.processingMs
              << " ms\n";

    // TEST 2: Initial overlap.

    reset();

    add(5, 1.0, 2.0, -0.5, 0.5);

    result = refiner.evaluate(

        snapshot, obstacles, 10.0
    );

    assert(result.valid);

    assert(result.status ==
        Status::InitialOverlap);

    assert(result.lowerTime == 0.0);
    assert(result.upperTime == 0.0);

    std::cout << "PASS: Initial overlap time\n";

    // TEST 3: Roadside obstacle.

    reset();

    add(1, 10.0, 20.0, 5.0, 6.0);

    result = refiner.evaluate(

        snapshot, obstacles, 10.0
    );

    assert(result.valid);

    assert(result.status ==
        Status::NoCandidate);

    std::cout << "PASS: Roadside obstacle rejection\n";

    // TEST 4: Empty valid obstacle snapshot.

    reset();

    result = refiner.evaluate(

        snapshot, obstacles, 10.0
    );

    assert(result.valid);

    assert(result.status ==
        Status::NoCandidate);

    std::cout << "PASS: Empty snapshot semantics\n";

    // TEST 5: Earliest obstacle selection.

    reset();

    add(90, 26.0, 27.0, -0.5, 0.5);

    add(10,  8.0,  9.0, -0.5, 0.5);

    result = refiner.evaluate(

        snapshot, obstacles, 10.0
    );

    assert(result.valid);
    assert(result.obstacleId == 10);

    assert(containsTime(

        result,

        (8.0 - 2.85) / 30.0
    ));

    std::cout << "PASS: Earliest obstacle selection\n";

    // TEST 6: Two obstacles in the same original
    // MPC interval, later obstacle listed first.

    reset();

    add(90, 17.5, 18.0, -0.5, 0.5);

    add(10, 16.0, 16.5, -0.5, 0.5);

    result = refiner.evaluate(

        snapshot, obstacles, 10.0
    );

    assert(result.valid);
    assert(result.obstacleId == 10);

    assert(containsTime(

        result,

        (16.0 - 2.85) / 30.0
    ));

    std::cout
        << "PASS: Earliest collision within same segment\n";

    // TEST 7: High-speed swept-only collision.

    auto fast = snapshot;

    fast.stateCount = 2;

    fast.states[1].x = 8.0;

    fast.states[0].vx = 80.0;
    fast.states[1].vx = 80.0;

    reset();

    add(77, 3.8, 4.2, -0.5, 0.5);

    result = refiner.evaluate(

        fast, obstacles, 10.0
    );

    assert(result.valid);

    assert(result.coarse.collidingFootprintCount == 0);

    assert(result.status ==
        Status::PotentialInterval);

    assert(containsTime(

        result,

        (3.8 - 2.85) / 80.0
    ));

    std::cout
        << "PASS: High-speed swept-only refinement\n";

    // TEST 8: Prediction age compensation.

    reset();

    add(42, 17.0, 18.0, -0.5, 0.5);

    result = refiner.evaluate(

        snapshot, obstacles, 10.10
    );

    assert(result.valid);

    assert(std::abs(

        result.lowerFromNow -

        (result.lowerTime - 0.10)

    ) < 1e-9);

    std::cout
        << "PASS: Prediction age compensation\n";

    // TEST 9: Stale input rejection.

    result = refiner.evaluate(

        snapshot, obstacles, 10.20
    );

    assert(!result.valid);

    assert(result.status == Status::Unknown);

    std::cout << "PASS: Stale input rejection\n";

    // TEST 10: Incomplete snapshot.

    reset();

    add(42, 17.0, 18.0, -0.5, 0.5);

    obstacles.complete = false;
    obstacles.rejectedCount = 1;

    ++obstacles.inputClusterCount;

    result = refiner.evaluate(

        snapshot, obstacles, 10.0
    );

    assert(!result.valid);

    assert(result.status == Status::Unknown);

    assert(result.coarse.hasCollision());

    std::cout
        << "PASS: Incomplete scan preserves coarse collision\n";

    // TEST 11: Computational limit.

    reset();

    add(42, 17.0, 18.0, -0.5, 0.5);

    result = refiner.evaluate(

        snapshot,

        obstacles,

        10.0,

        0.001,

        1
    );

    assert(!result.valid);
    assert(result.budgetExhausted);

    assert(result.status == Status::Unknown);
    assert(result.coarse.hasCollision());

    std::cout
        << "PASS: Computational limit and fallback\n";

    // TEST 12: Invalid resolution.

    result = refiner.evaluate(

        snapshot, obstacles, 10.0, 0.0
    );

    assert(!result.valid);

    std::cout << "PASS: Invalid resolution rejection\n";

    // TEST 13: Finer temporal resolution.

    result = refiner.evaluate(

        snapshot, obstacles, 10.0, 0.0001
    );

    assert(result.valid);

    assert(result.resolution <= 0.0001);

    assert(containsTime(result, analytical));

    std::cout << "PASS: Sub-millisecond refinement\n";

    // TEST 14: Rotational swept collision.
    //
    // Vehicle rotates in place from -45 to +45
    // degrees. Obstacle intersects the intermediate
    // footprint, but not the endpoint footprints.

    auto rotating = snapshot;

    constexpr double pi =
        3.14159265358979323846;

    rotating.stateCount = 2;

    rotating.states[0].x = 0.0;
    rotating.states[1].x = 0.0;

    rotating.states[0].heading = -pi / 4.0;
    rotating.states[1].heading =  pi / 4.0;

    rotating.states[0].vx = 0.0;
    rotating.states[1].vx = 0.0;

    reset();

    add(55, 2.7, 2.8, -0.05, 0.05);

    result = refiner.evaluate(

        rotating, obstacles, 10.0
    );

    assert(result.valid);

    assert(result.status ==
        Status::PotentialInterval);

    assert(result.coarse.collidingFootprintCount == 0);

    assert(result.resolution <= 0.001);

    std::cout
        << "PASS: Rotational swept collision refinement\n";

    // Maximum capacity benchmark.
    // One colliding obstacle listed last.

    reset();

    for (std::size_t i = 0; i < 1023; ++i) {

        const double x =

            static_cast<double>(i % 40) * 2.0;

        add(

            static_cast<std::uint32_t>(i + 100),

            x, x + 0.5,

            8.0, 8.5
        );
    }

    add(42, 17.0, 18.0, -0.5, 0.5);

    result = refiner.evaluate(

        snapshot, obstacles, 10.0
    );

    assert(result.valid);

    assert(result.status ==
        Status::PotentialInterval);

    assert(result.obstacleId == 42);

    assert(containsTime(result, analytical));

    std::cout
        << "PASS: Maximum capacity refinement\n";

    std::cout << "\n";
    std::cout << "===== COLLISION TIME BENCHMARK =====\n";

    std::cout << "Obstacles: "
              << obstacles.obstacleCount << "\n";

    std::cout << "Intervals tested: "
              << result.intervalsTested << "\n";

    std::cout << "Refinement polygon checks: "
              << result.polygonChecks << "\n";

    std::cout << "Maximum recursion depth: "
              << result.maximumDepth << "\n";

    std::cout << "Coarse collision time: "
              << result.coarse.processingMs
              << " ms\n";

    std::cout << "Total processing time: "
              << result.processingMs
              << " ms\n";

    std::cout << "Refined lower: "
              << result.lowerTime << " s\n";

    std::cout << "Refined upper: "
              << result.upperTime << " s\n";

    std::cout << "Resolution: "
              << result.resolution * 1000.0
              << " ms\n";

    std::cout
        << "\nPHASE 63.5.3 COLLISION TIME VALIDATION PASSED\n";

    return 0;
}
