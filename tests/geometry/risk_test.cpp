#include "track_corridor_prior_cases.h"
#include "multi_source_corridor_cases.h"
#include "avoidance_trajectory_cases.h"
#include "straight_stop_cases.h"
#include "lidar_ray_status_cases.h"
#include "braking_policy_cases.h"
#include "forward_hazard_cases.h"
#include "braking_distance_cases.h"
#include "hazard_persistence_cases.h"
#include "temporal_hazard_cases.h"
#include "geometry/PredictiveRiskAssessment.h"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <iostream>

using Status = f1::PredictiveRiskStatus;

int main() {

    if (!runTrackCorridorPriorCases()) {
        return 1;
    }


    if (!runMultiSourceCorridorCases()) {
        return 1;
    }


    if (!runAvoidanceTrajectoryCases()) {
        return 1;
    }


    if (!runStraightStopCases()) {
        return 1;
    }


    if (!runLiDARRayStatusCases()) {
        return 1;
    }


    if (!runBrakingPolicyCases()) {
        return 1;
    }


    if (!runForwardHazardCases()) {
        return 1;
    }


    if (!runBrakingDistanceCases()) {
        return 1;
    }

    if (!runTemporalHazardCases()) {
        return 1;
    }

    if (!runHazardPersistenceCases()) {
        return 1;
    }


    f1::PredictiveRiskAssessment assessor;

    f1::WorldObstacleGenerator generator;

    f1::WorldObstacleSnapshot obstacles;

    f1::PredictiveRiskConfig config;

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

    auto evaluate = [&]() {

        return assessor.evaluate(

            snapshot,

            obstacles,

            10.0,

            config
        );
    };

    // TEST 1: Valid empty snapshot.

    reset();

    auto result = evaluate();

    assert(result.valid);
    assert(result.complete);
    assert(result.geometryConsistent);

    assert(result.status ==
        Status::NoDetectedOverlap);

    assert(!result.clearance.minimumClearance.available);

    std::cout << "PASS: Empty snapshot classification\n";

    // TEST 2: Adequate detected clearance.

    reset();

    add(1, 10.0, 20.0, 5.0, 6.0);

    result = evaluate();

    assert(result.status ==
        Status::NoDetectedOverlap);

    assert(result.complete);

    assert(result.clearance.minimumClearance.distance
        > 1.0);

    std::cout << "PASS: Separated obstacle classification\n";

    // TEST 3: Low clearance.

    reset();

    add(42, 10.0, 20.0, 2.0, 3.0);

    result = evaluate();

    assert(result.status ==
        Status::LowClearance);

    assert(result.complete);

    assert(std::abs(

        result.clearance.minimumClearance.distance -

        0.8

    ) < 1e-8);

    std::cout << "PASS: Low clearance classification\n";

    // TEST 4: Configurable warning threshold.

    config.clearanceWarning = 0.5;

    result = evaluate();

    assert(result.status ==
        Status::NoDetectedOverlap);

    config.clearanceWarning = 1.0;

    std::cout << "PASS: Configurable warning threshold\n";

    // TEST 5: Future collision candidate.

    reset();

    add(42, 17.0, 18.0, -0.5, 0.5);

    result = evaluate();

    assert(result.status ==
        Status::CollisionCandidate);

    assert(result.complete);
    assert(result.geometryConsistent);

    assert(result.refinedIntervalAvailable);

    assert(result.clearance.minimumClearance.distance
        == 0.0);

    const double analytical =

        (17.0 - 2.85) / 30.0;

    assert(result.collisionTime.lowerTime
        <= analytical);

    assert(result.collisionTime.upperTime
        >= analytical);

    std::cout << "PASS: Refined collision classification\n";

    // TEST 6: Initial predicted overlap.

    reset();

    add(5, 1.0, 2.0, -0.5, 0.5);

    result = evaluate();

    assert(result.status ==
        Status::InitialOverlap);

    assert(result.hasCollisionCandidate());

    assert(result.clearance.initialClearance.distance
        == 0.0);

    std::cout << "PASS: Initial overlap classification\n";

    // TEST 7: Stale LiDAR snapshot.

    result = assessor.evaluate(

        snapshot, obstacles, 10.20, config
    );

    assert(!result.valid);

    assert(result.status ==
        Status::Unknown);

    std::cout << "PASS: Stale input rejection\n";

    // TEST 8: Incomplete snapshot without collision.

    reset();

    add(1, 50.0, 52.0, 5.0, 6.0);

    obstacles.complete = false;
    obstacles.rejectedCount = 1;

    ++obstacles.inputClusterCount;

    result = evaluate();

    assert(result.valid);
    assert(!result.complete);

    assert(result.status ==
        Status::Unknown);

    std::cout << "PASS: Incomplete scan remains unknown\n";

    // TEST 9: Incomplete snapshot with collision.

    reset();

    add(42, 17.0, 18.0, -0.5, 0.5);

    obstacles.complete = false;
    obstacles.rejectedCount = 1;

    ++obstacles.inputClusterCount;

    result = evaluate();

    assert(result.hasCollisionCandidate());

    assert(!result.complete);

    assert(result.refinementUnresolved);

    std::cout << "PASS: Incomplete scan preserves collision\n";

    // TEST 10: Refinement budget fallback.

    reset();

    add(42, 17.0, 18.0, -0.5, 0.5);

    config.maxRefinementChecks = 1;

    result = evaluate();

    assert(result.hasCollisionCandidate());

    assert(result.collisionTime.budgetExhausted);

    assert(result.refinementUnresolved);

    assert(!result.refinedIntervalAvailable);

    assert(result.collisionTime.coarse.hasCollision());

    config.maxRefinementChecks = 20000;

    std::cout << "PASS: Refinement budget fallback\n";

    // TEST 11: Invalid configuration.

    config.clearanceWarning = -1.0;

    result = evaluate();

    assert(!result.valid);

    config.clearanceWarning = 1.0;

    std::cout << "PASS: Invalid configuration rejection\n";

    // TEST 12: Metadata consistency.

    result = evaluate();

    assert(result.predictionSequence == 100);
    assert(result.obstacleScanSequence == 42);

    assert(result.clearance.predictionSequence == 100);

    assert(result.collisionTime.coarse.predictionSequence
        == 100);

    std::cout << "PASS: Unified assessment metadata\n";

    // TEST 13: Repeated assessment benchmark.
    // 20 warm-up iterations, 100 measured iterations.

    auto benchmark = [&](const char* name) {

        for (int i = 0; i < 20; ++i) {

            result = evaluate();

            assert(result.valid);
        }

        std::array<double, 100> times{};

        double sum = 0.0;

        for (auto& time : times) {

            result = evaluate();

            assert(result.valid);
            assert(result.complete);
            assert(result.geometryConsistent);

            time = result.processingMs;

            sum += time;
        }

        std::sort(times.begin(), times.end());

        std::cout << "\n===== " << name
                  << " =====\n";

        std::cout << "Obstacles: "
                  << obstacles.obstacleCount << "\n";

        std::cout << "Iterations: "
                  << times.size() << "\n";

        std::cout << "Mean: "
                  << sum / times.size() << " ms\n";

        std::cout << "P50: "
                  << (times[49] + times[50]) / 2.0
                  << " ms\n";

        std::cout << "P95: "
                  << times[94] << " ms\n";

        std::cout << "P99: "
                  << times[98] << " ms\n";

        std::cout << "Maximum: "
                  << times.back() << " ms\n";

        std::cout << "Last coarse collision: "
                  << result.collisionTime.coarse.processingMs
                  << " ms\n";

        std::cout << "Last collision + refinement: "
                  << result.collisionTime.processingMs
                  << " ms\n";

        std::cout << "Last clearance: "
                  << result.clearance.processingMs
                  << " ms\n";

        std::cout << "Refinement checks: "
                  << result.collisionTime.polygonChecks
                  << "\n";

        std::cout << "Budget exhausted: "
                  << result.collisionTime.budgetExhausted
                  << "\n";
    };

    // Scenario A: 50 roadside obstacles.

    reset();

    for (std::size_t i = 0; i < 50; ++i) {

        const double x = i * 0.8;

        add(

            static_cast<std::uint32_t>(i),

            x, x + 0.5,

            5.0, 5.5
        );
    }

    benchmark("50 OBSTACLES - NO COLLISION");

    assert(result.status ==
        Status::NoDetectedOverlap);

    // Scenario B: 100 obstacles with one
    // future collision candidate.

    reset();

    for (std::size_t i = 0; i < 99; ++i) {

        const double x = i * 0.4;

        add(

            static_cast<std::uint32_t>(i + 100),

            x, x + 0.5,

            5.0, 5.5
        );
    }

    add(42, 17.0, 18.0, -0.5, 0.5);

    benchmark("100 OBSTACLES - FUTURE COLLISION");

    assert(result.hasCollisionCandidate());

    assert(result.refinedIntervalAvailable);

    // Scenario C: Maximum capacity.
    // Colliding obstacle is deliberately last.

    reset();

    for (std::size_t i = 0; i < 1023; ++i) {

        const double x = (i % 40) * 2.0;

        add(

            static_cast<std::uint32_t>(i + 100),

            x, x + 0.5,

            8.0, 8.5
        );
    }

    add(42, 17.0, 18.0, -0.5, 0.5);

    benchmark("1024 OBSTACLES - FUTURE COLLISION");

    assert(result.hasCollisionCandidate());

    assert(result.refinedIntervalAvailable);

    assert(!result.collisionTime.budgetExhausted);

    std::cout
        << "\nPASS: Combined capacity and performance checks\n";

    std::cout
        << "\nPHASE 63.5.4 UNIFIED RISK VALIDATION PASSED\n";

    return 0;
}
