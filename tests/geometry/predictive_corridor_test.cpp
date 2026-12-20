#include "geometry/PredictiveCorridorChecker.h"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <iostream>
#include <vector>

using Status = f1::PredictiveCorridorStatus;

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

    float spacing,

    float startX = 0.0f

) {

    MockMesh mesh;

    for (std::size_t i = 0; i < sections; ++i) {

        const float x =
            startX + i * spacing;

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

    f1::PredictiveCorridorChecker checker;

    f1::CorridorContainmentChecker singleChecker;

    f1::WorldCorridorSnapshot corridor;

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

    MPCPredictionSnapshot snapshot{};

    snapshot.valid = true;
    snapshot.sequence = 100;
    snapshot.timestamp = 10.0;
    snapshot.dt = 0.1;
    snapshot.stateCount = 11;

    // 30 m/s, one-second prediction.
    // Vehicle moves from x=5 to x=35.

    for (std::size_t i = 0;
         i < snapshot.stateCount;
         ++i) {

        snapshot.states[i].time = i * 0.1;

        snapshot.states[i].x =
            5.0 + i * 3.0;

        snapshot.states[i].vx = 30.0;
    }

    auto evaluate = [&]() {

        return checker.evaluate(

            snapshot,

            corridor,

            10.0
        );
    };

    // TEST 1: Full horizon containment.

    auto result = evaluate();

    assert(result.valid);
    assert(result.complete);

    assert(result.status ==
        Status::FullyContained);

    assert(result.containedFootprints == 11);
    assert(result.containedSegments == 10);

    assert(near(result.minimumCoverageRatio, 1.0));

    std::cout << "PASS: Complete horizon containment\n";

    // TEST 2: Single topology validation.

    assert(result.topologyValidations == 1);
    assert(result.topology.valid);

    assert(result.triangleChecks == 210);

    std::cout << "PASS: Single topology validation\n";

    // TEST 3: Initial footprint coverage.

    assert(!result.initialIncomplete);

    assert(near(result.initialCoverageRatio, 1.0));

    std::cout << "PASS: Initial footprint coverage\n";

    // TEST 4: Confidence preservation.

    assert(near(result.minimumConfidence, 0.8));

    std::cout << "PASS: Horizon confidence preservation\n";

    // TEST 5: Future lateral departure
    // from the inferred corridor.

    auto lateral = snapshot;

    for (std::size_t i = 0;
         i < lateral.stateCount;
         ++i) {

        lateral.states[i].y = i * 0.6;
    }

    result = checker.evaluate(

        lateral, corridor, 10.0
    );

    assert(result.valid);

    assert(result.status ==
        Status::PartialCoverage);

    assert(result.partialSegments > 0);

    assert(result.minimumCoverageRatio < 1.0);

    assert(!result.initialIncomplete);

    assert(std::isfinite(
        result.firstIncompleteStartTime
    ));

    std::cout << "PASS: Future lateral coverage loss\n";

    // TEST 6: First incomplete interval.

    assert(near(

        result.firstIncompleteStartTime,

        0.6
    ));

    assert(near(

        result.firstIncompleteEndTime,

        0.7
    ));

    assert(result.firstIncompleteSegment == 6);

    std::cout << "PASS: First incomplete interval\n";

    std::cout << "  Interval: "
              << result.firstIncompleteStartTime
              << " - "
              << result.firstIncompleteEndTime
              << " s\n";

    // TEST 7: Entire prediction outside corridor.

    auto outside = snapshot;

    for (std::size_t i = 0;
         i < outside.stateCount;
         ++i) {

        outside.states[i].y = 20.0;
    }

    result = checker.evaluate(

        outside, corridor, 10.0
    );

    assert(result.valid);

    assert(result.status ==
        Status::NoCoverage);

    assert(result.minimumCoverageRatio == 0.0);

    assert(result.initialIncomplete);

    assert(result.uncoveredFootprints == 11);

    assert(result.uncoveredSegments == 10);

    std::cout << "PASS: Entire horizon uncovered\n";

    // TEST 8: Prediction exceeds forward
    // corridor coverage, not necessarily
    // a physical road boundary.

    auto shortCorridor = makeCorridor(3, 10.0f);

    assert(build(shortCorridor));

    result = evaluate();

    assert(result.valid);

    assert(result.status ==
        Status::PartialCoverage);

    assert(result.uncoveredSegments > 0);

    std::cout << "PASS: Forward coverage exhaustion\n";

    // TEST 9: Initial partial coverage.

    assert(build(mesh));

    auto initial = snapshot;

    initial.states[0].x = 0.0;

    result = checker.evaluate(

        initial, corridor, 10.0
    );

    assert(result.initialIncomplete);

    assert(near(result.initialCoverageRatio, 0.5));

    assert(result.firstIncompleteStartTime == 0.0);

    std::cout << "PASS: Initial incomplete coverage\n";

    // TEST 10: Missing mesh interval between
    // two individually contained endpoint poses.

    auto gap = makeCorridor(5, 5.0f);

    // Remove corridor section x=5 to x=10.

    gap.indices.erase(

        gap.indices.begin() + 6,

        gap.indices.begin() + 12
    );

    assert(build(gap));

    auto jumping = snapshot;

    jumping.stateCount = 2;

    jumping.states[0].x = 2.85;
    jumping.states[1].x = 13.0;

    // Extend the first section to x=6 so both
    // endpoint footprints are fully contained.

    gap.vertices[2].x = 6.0f;
    gap.vertices[3].x = 6.0f;

    assert(build(gap));

    result = checker.evaluate(

        jumping, corridor, 10.0
    );

    assert(result.valid);

    assert(result.containedFootprints == 2);

    assert(result.partialSegments == 1);

    assert(result.status ==
        Status::PartialCoverage);

    assert(result.minimumCoverageRatio < 1.0);

    std::cout << "PASS: Swept-only coverage gap\n";

    // TEST 11: Stale corridor.

    assert(build(mesh));

    result = checker.evaluate(

        snapshot, corridor, 10.20
    );

    assert(!result.valid);

    assert(result.status == Status::Unknown);

    std::cout << "PASS: Stale corridor rejection\n";

    // TEST 12: Stale MPC prediction.

    auto stale = snapshot;

    stale.timestamp = 9.0;

    result = checker.evaluate(

        stale, corridor, 10.0
    );

    assert(!result.valid);

    std::cout << "PASS: Stale prediction rejection\n";

    // TEST 13: Duplicate corridor triangle.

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

    result = evaluate();

    assert(!result.valid);

    assert(!result.topology.valid);

    assert(result.topology.overlappingPairs == 1);

    std::cout << "PASS: Invalid topology rejection\n";

    // TEST 14: Invalid prediction state.

    assert(build(mesh));

    auto invalid = snapshot;

    invalid.states[3].x =
        std::numeric_limits<double>::quiet_NaN();

    result = checker.evaluate(

        invalid, corridor, 10.0
    );

    assert(!result.valid);

    std::cout << "PASS: Invalid prediction rejection\n";

    // TEST 15: Incomplete corridor snapshot.

    corridor.complete = false;

    result = evaluate();

    assert(!result.valid);

    std::cout << "PASS: Incomplete corridor rejection\n";

    // TEST 16: Maximum capacity corridor.

    auto large = makeCorridor(

        1024, 0.1f
    );

    assert(build(large));

    result = evaluate();

    assert(result.valid);
    assert(result.complete);

    assert(result.status ==
        Status::FullyContained);

    assert(result.topologyValidations == 1);

    assert(result.triangleChecks == 2046 * 21);

    std::cout << "PASS: Maximum corridor capacity\n";

    // TEST 17: Compare every cached assessment
    // against the original standalone interface.

    f1::MPCFootprintPrediction occupancy;

    assert(occupancy.build(snapshot, 10.0));

    double repeatedValidationMs = 0.0;

    for (std::size_t i = 0;
         i < occupancy.footprintCount;
         ++i) {

        const auto original =
            singleChecker.evaluate(

                occupancy.footprints[i].corners,

                4,

                corridor,

                10.0
            );

        assert(original.valid);

        assert(

            original.status ==
                result.footprints[i].status
        );

        assert(near(

            original.coveredArea,

            result.footprints[i].coveredArea
        ));

        repeatedValidationMs += original.processingMs;
    }

    for (std::size_t i = 0;
         i < occupancy.segmentCount;
         ++i) {

        const auto& segment =
            occupancy.segments[i];

        const auto original =
            singleChecker.evaluate(

                segment.vertices,

                segment.vertexCount,

                corridor,

                10.0
            );

        assert(original.valid);

        assert(

            original.status ==
                result.segments[i].status
        );

        assert(near(

            original.coveredArea,

            result.segments[i].coveredArea
        ));

        repeatedValidationMs += original.processingMs;
    }

    std::cout
        << "PASS: Cached and standalone results match\n";

    std::cout << "\n";
    std::cout << "===== VALIDATION REUSE BENCHMARK =====\n";

    std::cout << "Corridor triangles: "
              << corridor.triangleCount << "\n";

    std::cout << "Footprints: "
              << result.footprintCount << "\n";

    std::cout << "Swept segments: "
              << result.segmentCount << "\n";

    std::cout << "Topology validations: "
              << result.topologyValidations << "\n";

    std::cout << "Topology pair checks: "
              << result.topology.pairChecks << "\n";

    std::cout << "Containment triangle checks: "
              << result.triangleChecks << "\n";

    std::cout << "Exact clipping checks: "
              << result.exactClippingChecks << "\n";

    std::cout << "Topology processing: "
              << result.topology.processingMs << " ms\n";

    std::cout << "Repeated-validation processing: "
              << repeatedValidationMs << " ms\n";

    std::cout << "Single-validation processing: "
              << result.processingMs << " ms\n";

    std::cout << "Measured speedup: "
              << repeatedValidationMs /
                 result.processingMs
              << "x\n";

    // Repeated timing benchmark.

    for (int i = 0; i < 10; ++i) {

        result = evaluate();

        assert(result.valid);
    }

    std::array<double, 100> times{};

    double sum = 0.0;

    for (auto& time : times) {

        result = evaluate();

        assert(result.valid);

        assert(result.status ==
            Status::FullyContained);

        time = result.processingMs;

        sum += time;
    }

    std::sort(times.begin(), times.end());

    std::cout << "\n";
    std::cout << "===== 100-ITERATION BENCHMARK =====\n";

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

    std::cout
        << "\nPHASE 63.6.4 PREDICTIVE CORRIDOR VALIDATION PASSED\n";

    return 0;
}
