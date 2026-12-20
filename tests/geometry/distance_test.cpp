#include "geometry/ConvexPolygonDistance.h"
#include "geometry/WorldObstacleGeometry.h"
#include "geometry/MPCFootprintPrediction.h"

#include <cassert>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>

using Distance = f1::ConvexPolygonDistance;

constexpr double pi =
    3.14159265358979323846;

bool near(double a, double b) {

    return std::abs(a - b) < 1e-8;
}

int main() {

    f1::VehicleFootprintGenerator generator;

    const auto ego =
        generator.generate(0.0, 0.0, 0.0);

    // TEST 1: Longitudinal clearance.

    const auto ahead =
        generator.generate(10.0, 0.0, 0.0);

    auto result = Distance::calculate(

        ego.corners, 4,
        ahead.corners, 4
    );

    assert(result.valid);
    assert(!result.intersecting);
    assert(result.closestPointsValid);

    assert(near(result.distance, 4.30));

    std::cout
        << "PASS: Longitudinal clearance = "
        << result.distance << " m\n";

    // TEST 2: Lateral clearance.

    const auto beside =
        generator.generate(0.0, 5.0, 0.0);

    result = Distance::calculate(

        ego.corners, 4,
        beside.corners, 4
    );

    assert(result.valid);
    assert(near(result.distance, 2.60));

    std::cout
        << "PASS: Lateral clearance = "
        << result.distance << " m\n";

    // TEST 3: Diagonal corner-to-corner distance.

    const auto diagonal =
        generator.generate(8.70, 6.40, 0.0);

    result = Distance::calculate(

        ego.corners, 4,
        diagonal.corners, 4
    );

    assert(result.valid);

    // 3 m longitudinal gap.
    // 4 m lateral gap.
    // Euclidean distance = 5 m.

    assert(near(result.distance, 5.0));

    std::cout
        << "PASS: Diagonal clearance = "
        << result.distance << " m\n";

    // TEST 4: Overlapping polygons.

    const auto overlap =
        generator.generate(1.0, 0.0, 0.0);

    result = Distance::calculate(

        ego.corners, 4,
        overlap.corners, 4
    );

    assert(result.valid);
    assert(result.intersecting);
    assert(result.distance == 0.0);
    assert(!result.closestPointsValid);

    std::cout
        << "PASS: Overlap clearance = 0 m\n";

    // TEST 5: Edge contact.

    const auto touching =
        generator.generate(5.70, 0.0, 0.0);

    result = Distance::calculate(

        ego.corners, 4,
        touching.corners, 4
    );

    assert(result.valid);
    assert(result.intersecting);
    assert(result.distance == 0.0);

    std::cout << "PASS: Edge contact\n";

    // TEST 6: Rotated parallel polygons.

    const auto rotatedA =
        generator.generate(0.0, 0.0, pi / 4.0);

    constexpr double separation = 3.40;

    const auto rotatedB =
        generator.generate(

            -separation * std::sin(pi / 4.0),

             separation * std::cos(pi / 4.0),

             pi / 4.0
        );

    result = Distance::calculate(

        rotatedA.corners, 4,
        rotatedB.corners, 4
    );

    assert(result.valid);
    assert(!result.intersecting);
    assert(near(result.distance, 1.0));

    std::cout
        << "PASS: Rotated polygon clearance = "
        << result.distance << " m\n";

    // TEST 7: Complete containment.

    const std::array<f1::FootprintPoint, 4> small{{

        {-0.5, -0.5},
        { 0.5, -0.5},
        { 0.5,  0.5},
        {-0.5,  0.5}
    }};

    result = Distance::calculate(

        ego.corners, 4,
        small, 4
    );

    assert(result.valid);
    assert(result.intersecting);
    assert(result.distance == 0.0);

    std::cout << "PASS: Polygon containment\n";

    // TEST 8: Symmetry.

    const auto forward = Distance::calculate(

        ego.corners, 4,
        diagonal.corners, 4
    );

    const auto reverse = Distance::calculate(

        diagonal.corners, 4,
        ego.corners, 4
    );

    assert(forward.valid);
    assert(reverse.valid);

    assert(near(

        forward.distance,

        reverse.distance
    ));

    std::cout << "PASS: Distance symmetry\n";

    // TEST 9: Closest point consistency.

    const double witnessDistance = std::hypot(

        forward.closestPointA.x -
        forward.closestPointB.x,

        forward.closestPointA.y -
        forward.closestPointB.y
    );

    assert(near(

        witnessDistance,

        forward.distance
    ));

    std::cout << "PASS: Closest point consistency\n";

    // TEST 10: Large world coordinates.

    const auto worldA =
        generator.generate(1e6, 1e6, 0.0);

    const auto worldB =
        generator.generate(1e6 + 10.0, 1e6, 0.0);

    result = Distance::calculate(

        worldA.corners, 4,
        worldB.corners, 4
    );

    assert(result.valid);
    assert(near(result.distance, 4.30));

    std::cout << "PASS: Large world coordinates\n";

    // TEST 11: Invalid polygon rejection.

    auto invalid = small;

    invalid[0].x =
        std::numeric_limits<double>::quiet_NaN();

    result = Distance::calculate(

        ego.corners, 4,
        invalid, 4
    );

    assert(!result.valid);

    assert(!Distance::calculate(

        ego.corners, 2,
        small, 4

    ).valid);

    std::cout << "PASS: Invalid geometry rejection\n";

    // TEST 12: Real world obstacle geometry.

    f1::WorldObstacleGenerator obstacleGenerator;

    f1::LocalObstacleBounds bounds;

    bounds.id = 42;

    bounds.minimum = {10.0, -0.5, 0.0};
    bounds.maximum = {12.0,  0.5, 1.0};

    bounds.pointCount = 100;

    f1::ObstacleScanPose pose;

    pose.valid = true;
    pose.timestamp = 10.0;
    pose.sequence = 20;

    const auto obstacle =
        obstacleGenerator.generate(

            bounds, pose, 10.0, 20
        );

    assert(obstacle.valid);

    result = Distance::calculate(

        ego.corners, 4,

        obstacle.polygon,
        obstacle.vertexCount
    );

    assert(result.valid);
    assert(near(result.distance, 7.15));

    std::cout
        << "PASS: World obstacle clearance = "
        << result.distance << " m\n";

    // TEST 13: Swept-envelope clearance.

    MPCPredictionSnapshot snapshot{};

    snapshot.valid = true;
    snapshot.timestamp = 10.0;
    snapshot.sequence = 100;
    snapshot.dt = 0.1;
    snapshot.stateCount = 2;

    snapshot.states[0].time = 0.0;
    snapshot.states[1].time = 0.1;

    snapshot.states[1].x = 3.0;

    f1::MPCFootprintPrediction prediction;

    assert(prediction.build(snapshot, 10.0));

    const auto& segment =
        prediction.segments[0];

    result = Distance::calculate(

        segment.vertices,
        segment.vertexCount,

        obstacle.polygon,
        obstacle.vertexCount
    );

    assert(result.valid);

    assert(near(result.distance, 4.15));

    std::cout
        << "PASS: Swept-envelope clearance = "
        << result.distance << " m\n";

    // TEST 14: Very small positive gap.

    const auto close =
        generator.generate(5.7001, 0.0, 0.0);

    result = Distance::calculate(

        ego.corners, 4,
        close.corners, 4
    );

    assert(result.valid);
    assert(!result.intersecting);

    assert(near(result.distance, 0.0001));

    std::cout << "PASS: Small positive clearance\n";

    // Performance benchmark.

    constexpr int iterations = 100000;

    double accumulatedDistance = 0.0;

    const auto start =
        std::chrono::steady_clock::now();

    for (int i = 0; i < iterations; ++i) {

        const double x =
            8.0 + (i % 2000) * 0.01;

        const auto target =
            generator.generate(x, 4.0, 0.35);

        const auto measurement =
            Distance::calculate(

                ego.corners, 4,

                target.corners, 4
            );

        assert(measurement.valid);

        accumulatedDistance +=
            measurement.distance;
    }

    const double elapsedMs =
        std::chrono::duration<double, std::milli>(

            std::chrono::steady_clock::now() -
            start

        ).count();

    std::cout << "\n";
    std::cout << "===== CLEARANCE BENCHMARK =====\n";

    std::cout << "Distance calculations: "
              << iterations << "\n";

    std::cout << "Accumulated distance: "
              << accumulatedDistance << " m\n";

    std::cout << "Total time: "
              << elapsedMs << " ms\n";

    std::cout << "Average per iteration: "
              << elapsedMs * 1000.0 / iterations
              << " us\n";

    std::cout
        << "\nPHASE 63.5.1 POLYGON DISTANCE VALIDATION PASSED\n";

    return 0;
}
