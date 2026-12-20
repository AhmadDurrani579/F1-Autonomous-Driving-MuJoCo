#include "geometry/CorridorContainmentChecker.h"
#include "geometry/MPCFootprintPrediction.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
#include <vector>

using Status = f1::CorridorContainmentStatus;

struct MockVertex {

    float x;
    float y;
    float z;
    float confidence;
};

struct MockStatistics {

    bool valid = true;
};

struct MockMesh {

    std::vector<MockVertex> vertices;

    std::vector<std::uint32_t> indices;

    MockStatistics statistics;
};

bool near(double a, double b) {

    return std::abs(a - b) < 1e-6;
}

MockMesh makeCorridor(

    std::size_t sections,

    float spacing

) {

    MockMesh mesh;

    for (std::size_t i = 0;
         i < sections;
         ++i) {

        const float x = i * spacing;

        mesh.vertices.push_back({

            x, 5.0f, 0.0f, 0.8f
        });

        mesh.vertices.push_back({

            x, -5.0f, 0.0f, 0.8f
        });

        if (i + 1 < sections) {

            const auto base =
                static_cast<std::uint32_t>(i * 2);

            mesh.indices.insert(

                mesh.indices.end(),

                {

                    base,
                    base + 1,
                    base + 2,

                    base + 1,
                    base + 3,
                    base + 2
                }
            );
        }
    }

    return mesh;
}

int main() {

    f1::WorldCorridorAdapter adapter;

    f1::CorridorContainmentChecker checker;

    f1::WorldCorridorSnapshot corridor;

    f1::VehicleFootprintGenerator generator;

    f1::ObstacleScanPose pose;

    pose.valid = true;
    pose.timestamp = 10.0;
    pose.sequence = 42;

    auto mesh = makeCorridor(6, 10.0f);

    auto build = [&](const MockMesh& source) {

        return adapter.build(

            source,

            pose,

            10.0, 42,

            true,

            corridor
        );
    };

    assert(build(mesh));

    auto evaluate = [&](

        double x,

        double y,

        double heading = 0.0,

        double time = 10.0

    ) {

        const auto footprint =
            generator.generate(x, y, heading);

        assert(footprint.valid);

        return checker.evaluate(

            footprint.corners,

            4,

            corridor,

            time
        );
    };

    // TEST 1: Valid corridor topology.

    auto topology =
        checker.validateTopology(corridor, 10.0);

    assert(topology.valid);
    assert(topology.triangleCount == 10);
    assert(topology.overlappingPairs == 0);

    std::cout << "PASS: Valid corridor topology\n";

    // TEST 2: Full containment.

    auto result = evaluate(15.0, 0.0);

    assert(result.valid);
    assert(result.status == Status::Contained);
    assert(near(result.polygonArea, 13.68));
    assert(near(result.coveredArea, 13.68));
    assert(near(result.coverageRatio, 1.0));

    std::cout
        << "PASS: Full vehicle containment = 100%\n";

    // TEST 3: Exact lateral boundary contact.

    result = evaluate(15.0, 3.8);

    assert(result.status == Status::Contained);
    assert(near(result.coverageRatio, 1.0));

    std::cout << "PASS: Boundary contact containment\n";

    // TEST 4: Half covered.

    result = evaluate(15.0, 5.0);

    assert(result.status == Status::PartiallyCovered);
    assert(near(result.coverageRatio, 0.5));
    assert(near(result.coveredArea, 6.84));

    std::cout << "PASS: Half containment = 50%\n";

    // TEST 5: Three-quarters covered.

    result = evaluate(15.0, 4.4);

    assert(result.status == Status::PartiallyCovered);
    assert(near(result.coverageRatio, 0.75));
    assert(near(result.coveredArea, 10.26));
    assert(near(result.uncoveredArea, 3.42));

    std::cout << "PASS: Partial containment = 75%\n";

    // TEST 6: Fully outside corridor.

    result = evaluate(15.0, 10.0);

    assert(result.status == Status::Uncovered);
    assert(near(result.coverageRatio, 0.0));

    std::cout << "PASS: Outside corridor = 0%\n";

    // TEST 7: Rotated vehicle.

    constexpr double pi =
        3.14159265358979323846;

    result = evaluate(15.0, 0.0, pi / 4.0);

    assert(result.status == Status::Contained);
    assert(near(result.coverageRatio, 1.0));

    std::cout << "PASS: Rotated vehicle containment\n";

    // TEST 8: Triangle seam crossing.

    result = evaluate(20.0, 0.0);

    assert(result.status == Status::Contained);
    assert(near(result.coveredArea, 13.68));
    assert(result.contributingTriangles >= 2);

    std::cout << "PASS: Multi-triangle containment\n";

    // TEST 9: Forward coverage endpoint.

    result = evaluate(50.0, 0.0);

    assert(result.status == Status::PartiallyCovered);
    assert(near(result.coverageRatio, 0.5));

    std::cout << "PASS: Forward coverage limit\n";

    // TEST 10: Rear coverage endpoint.

    result = evaluate(0.0, 0.0);

    assert(result.status == Status::PartiallyCovered);
    assert(near(result.coverageRatio, 0.5));

    std::cout << "PASS: Rear coverage limit\n";

    // TEST 11: Confidence preservation.

    result = evaluate(15.0, 0.0);

    assert(near(result.minimumConfidence, 0.8));

    std::cout << "PASS: Contributing triangle confidence\n";

    // TEST 12: Stale corridor.

    result = evaluate(15.0, 0.0, 0.0, 10.20);

    assert(!result.valid);
    assert(result.status == Status::Unknown);

    std::cout << "PASS: Stale corridor rejection\n";

    // TEST 13: Duplicate triangle.

    auto duplicate = mesh;

    duplicate.indices.insert(

        duplicate.indices.end(),

        {

            mesh.indices[0],

            mesh.indices[1],

            mesh.indices[2]
        }
    );

    assert(build(duplicate));

    topology = checker.validateTopology(

        corridor,

        10.0
    );

    assert(!topology.valid);
    assert(topology.overlappingPairs == 1);

    result = evaluate(15.0, 0.0);

    assert(!result.valid);

    std::cout << "PASS: Duplicate triangle rejection\n";

    // TEST 14: Non-identical overlapping triangle.

    auto overlapping = mesh;

    const auto offset =
        static_cast<std::uint32_t>(
            overlapping.vertices.size()
        );

    overlapping.vertices.push_back(
        {2.0f, 0.0f, 0.0f, 0.8f}
    );

    overlapping.vertices.push_back(
        {8.0f, 0.0f, 0.0f, 0.8f}
    );

    overlapping.vertices.push_back(
        {5.0f, 3.0f, 0.0f, 0.8f}
    );

    overlapping.indices.insert(

        overlapping.indices.end(),

        {offset, offset + 1, offset + 2}
    );

    assert(build(overlapping));

    topology = checker.validateTopology(

        corridor,

        10.0
    );

    assert(!topology.valid);

    std::cout << "PASS: Overlapping triangle rejection\n";

    // TEST 15: Missing corridor section.
    // Remove the interval from x=10 to x=20.

    auto gap = mesh;

    gap.indices.erase(

        gap.indices.begin() + 6,

        gap.indices.begin() + 12
    );

    assert(build(gap));

    result = evaluate(10.0, 0.0);

    assert(result.valid);
    assert(result.status == Status::PartiallyCovered);
    assert(near(result.coverageRatio, 0.5));

    result = evaluate(15.0, 0.0);

    assert(result.status == Status::Uncovered);

    std::cout << "PASS: Missing corridor coverage detected\n";

    // TEST 16: Invalid vehicle polygon.

    assert(build(mesh));

    auto invalid =
        generator.generate(15.0, 0.0, 0.0);

    invalid.corners[0].x =

        std::numeric_limits<double>::quiet_NaN();

    result = checker.evaluate(

        invalid.corners,

        4,

        corridor,

        10.0
    );

    assert(!result.valid);

    std::cout << "PASS: Invalid vehicle polygon rejection\n";

    // TEST 17: Actual swept-envelope containment.

    MPCPredictionSnapshot prediction{};

    prediction.valid = true;
    prediction.timestamp = 10.0;
    prediction.sequence = 100;
    prediction.dt = 0.1;
    prediction.stateCount = 2;

    prediction.states[0].time = 0.0;
    prediction.states[0].x = 10.0;

    prediction.states[1].time = 0.1;
    prediction.states[1].x = 13.0;

    f1::MPCFootprintPrediction occupancy;

    assert(occupancy.build(prediction, 10.0));

    const auto& segment =
        occupancy.segments[0];

    result = checker.evaluate(

        segment.vertices,

        segment.vertexCount,

        corridor,

        10.0
    );

    assert(result.status == Status::Contained);
    assert(near(result.polygonArea, 20.88));
    assert(near(result.coveredArea, 20.88));

    std::cout << "PASS: Swept-envelope containment\n";

    // TEST 18: Reverse polygon winding.

    auto reversed =
        generator.generate(15.0, 0.0, 0.0);

    std::reverse(

        reversed.corners.begin(),

        reversed.corners.end()
    );

    result = checker.evaluate(

        reversed.corners,

        4,

        corridor,

        10.0
    );

    assert(result.status == Status::Contained);

    std::cout << "PASS: Reverse polygon winding\n";

    // TEST 19: Maximum vertex capacity.

    auto large = makeCorridor(1024, 0.1f);

    assert(build(large));

    topology = checker.validateTopology(

        corridor,

        10.0
    );

    assert(topology.valid);

    result = evaluate(40.0, 0.0);

    assert(result.valid);
    assert(result.status == Status::Contained);
    assert(near(result.coverageRatio, 1.0));

    std::cout << "PASS: Maximum vertex capacity containment\n";

    std::cout << "\n";
    std::cout << "===== TOPOLOGY BENCHMARK =====\n";

    std::cout << "Vertices: "
              << corridor.vertexCount << "\n";

    std::cout << "Triangles: "
              << topology.triangleCount << "\n";

    std::cout << "Triangle pair checks: "
              << topology.pairChecks << "\n";

    std::cout << "Broad-phase rejections: "
              << topology.broadPhaseRejections << "\n";

    std::cout << "Exact overlap checks: "
              << topology.exactChecks << "\n";

    std::cout << "Topology processing: "
              << topology.processingMs << " ms\n";

    std::cout << "\n";
    std::cout << "===== CONTAINMENT BENCHMARK =====\n";

    std::cout << "Triangle checks: "
              << result.triangleChecks << "\n";

    std::cout << "Exact clipping checks: "
              << result.exactChecks << "\n";

    std::cout << "Contributing triangles: "
              << result.contributingTriangles << "\n";

    std::cout << "Vehicle area: "
              << result.polygonArea << " m2\n";

    std::cout << "Covered area: "
              << result.coveredArea << " m2\n";

    std::cout << "Coverage ratio: "
              << result.coverageRatio * 100.0 << "%\n";

    std::cout << "Total processing: "
              << result.processingMs << " ms\n";

    std::cout
        << "\nPHASE 63.6.3 CORRIDOR CONTAINMENT VALIDATION PASSED\n";

    return 0;
}
