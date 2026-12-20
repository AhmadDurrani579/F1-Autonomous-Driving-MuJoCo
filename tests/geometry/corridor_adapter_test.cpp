#include "geometry/WorldCorridorSnapshot.h"

#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
#include <vector>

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

int main() {

    f1::WorldCorridorAdapter adapter;

    f1::WorldCorridorSnapshot snapshot;

    f1::ObstacleScanPose pose;

    pose.valid = true;
    pose.timestamp = 10.0;
    pose.sequence = 42;

    MockMesh mesh;

    // Straight corridor: 50 m long, 10 m wide.

    for (std::uint32_t i = 0; i <= 5; ++i) {

        const float x = i * 10.0f;

        mesh.vertices.push_back({

            x, 5.0f, 0.0f, 0.8f
        });

        mesh.vertices.push_back({

            x, -5.0f, 0.0f, 0.8f
        });
    }

    for (std::uint32_t i = 0; i < 5; ++i) {

        const auto base = i * 2;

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

    auto build = [&]() {

        return adapter.build(

            mesh,

            pose,

            10.0,

            42,

            true,

            snapshot
        );
    };

    // TEST 1: Valid corridor conversion.

    assert(build());

    assert(snapshot.valid);
    assert(snapshot.complete);

    assert(snapshot.vertexCount == 12);
    assert(snapshot.triangleCount == 10);

    assert(near(

        snapshot.totalTriangleArea,

        500.0
    ));

    std::cout << "PASS: Corridor mesh conversion\n";

    std::cout << "  Vertices: "
              << snapshot.vertexCount << "\n";

    std::cout << "  Triangles: "
              << snapshot.triangleCount << "\n";

    std::cout << "  Area: "
              << snapshot.totalTriangleArea
              << " m2\n";

    // TEST 2: Confidence preservation.

    assert(near(

        snapshot.minimumConfidence,

        0.8
    ));

    assert(near(

        snapshot.triangles[0].confidence,

        0.8
    ));

    std::cout << "PASS: Confidence preservation\n";

    // TEST 3: World translation.

    pose.position = {100.0, 200.0, 0.8};

    assert(build());

    assert(near(snapshot.vertices[0].x, 100.0));
    assert(near(snapshot.vertices[0].y, 205.0));
    assert(near(snapshot.vertices[0].z, 0.8));

    assert(near(snapshot.totalTriangleArea, 500.0));

    std::cout << "PASS: World translation\n";

    // TEST 4: 90-degree yaw rotation.

    pose.rotation = {

        0.0, -1.0, 0.0,
        1.0,  0.0, 0.0,
        0.0,  0.0, 1.0
    };

    assert(build());

    assert(near(snapshot.vertices[0].x, 95.0));
    assert(near(snapshot.vertices[0].y, 200.0));

    assert(near(snapshot.totalTriangleArea, 500.0));

    std::cout << "PASS: Yaw transformation\n";

    // TEST 5: Full 3D transformation.
    // Pitch changes projected XY area.

    constexpr double pi =
        3.14159265358979323846;

    const double pitch = pi / 6.0;

    pose.rotation = {

        std::cos(pitch),  0.0, std::sin(pitch),
        0.0,             1.0, 0.0,
        -std::sin(pitch), 0.0, std::cos(pitch)
    };

    assert(build());

    assert(near(

        snapshot.totalTriangleArea,

        500.0 * std::cos(pitch)
    ));

    std::cout << "PASS: Tilted corridor projection\n";

    // TEST 6: Triangle winding normalization.

    std::swap(mesh.indices[0], mesh.indices[1]);

    assert(build());

    for (std::size_t i = 0;
         i < snapshot.triangleCount;
         ++i) {

        const auto& triangle =
            snapshot.triangles[i];

        const auto& a =
            snapshot.vertices[triangle.indices[0]];

        const auto& b =
            snapshot.vertices[triangle.indices[1]];

        const auto& c =
            snapshot.vertices[triangle.indices[2]];

        const double area =

            (b.x - a.x) * (c.y - a.y) -

            (b.y - a.y) * (c.x - a.x);

        assert(area > 0.0);
    }

    std::cout << "PASS: Triangle winding normalization\n";

    // TEST 7: Invalid index.

    auto invalid = mesh;

    invalid.indices[0] = 99999;

    assert(!adapter.build(

        invalid, pose,

        10.0, 42,

        true,

        snapshot
    ));

    assert(!snapshot.valid);
    assert(snapshot.vertexCount == 0);

    std::cout << "PASS: Invalid index rejection\n";

    // TEST 8: Degenerate triangle.

    invalid = mesh;

    invalid.indices[0] = invalid.indices[1];

    assert(!adapter.build(

        invalid, pose,

        10.0, 42,

        true,

        snapshot
    ));

    std::cout << "PASS: Degenerate triangle rejection\n";

    // TEST 9: Non-finite vertex.

    invalid = mesh;

    invalid.vertices[0].x =
        std::numeric_limits<float>::quiet_NaN();

    assert(!adapter.build(

        invalid, pose,

        10.0, 42,

        true,

        snapshot
    ));

    std::cout << "PASS: Non-finite vertex rejection\n";

    // TEST 10: Invalid confidence.

    invalid = mesh;

    invalid.vertices[0].confidence = 1.5f;

    assert(!adapter.build(

        invalid, pose,

        10.0, 42,

        true,

        snapshot
    ));

    std::cout << "PASS: Invalid confidence rejection\n";

    // TEST 11: Invalid source mesh.

    invalid = mesh;

    invalid.statistics.valid = false;

    assert(!adapter.build(

        invalid, pose,

        10.0, 42,

        true,

        snapshot
    ));

    std::cout << "PASS: Invalid mesh rejection\n";

    // TEST 12: Synchronization.

    assert(!adapter.build(

        mesh, pose,

        10.01, 42,

        true,

        snapshot
    ));

    assert(!adapter.build(

        mesh, pose,

        10.0, 43,

        true,

        snapshot
    ));

    std::cout << "PASS: Scan synchronization rejection\n";

    // TEST 13: Freshness.

    assert(build());

    assert(snapshot.isFresh(10.10));

    assert(!snapshot.isFresh(10.20));

    assert(!snapshot.isFresh(9.90));

    std::cout << "PASS: Corridor freshness\n";

    // TEST 14: Vertex capacity overflow.

    invalid = mesh;

    invalid.vertices.resize(

        snapshot.kMaxVertices + 1,

        {0.0f, 0.0f, 0.0f, 0.8f}
    );

    assert(!adapter.build(

        invalid, pose,

        10.0, 42,

        true,

        snapshot
    ));

    std::cout << "PASS: Vertex capacity rejection\n";

    // TEST 15: Maximum capacity corridor.
    // 1024 sections, 2048 vertices.

    MockMesh large;

    for (std::uint32_t i = 0; i < 1024; ++i) {

        const float x = i * 0.1f;

        large.vertices.push_back({

            x, 5.0f, 0.0f, 0.8f
        });

        large.vertices.push_back({

            x, -5.0f, 0.0f, 0.8f
        });

        if (i < 1023) {

            const auto base = i * 2;

            large.indices.insert(

                large.indices.end(),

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

    pose.position = {};

    pose.rotation = {

        1.0, 0.0, 0.0,
        0.0, 1.0, 0.0,
        0.0, 0.0, 1.0
    };

    assert(adapter.build(

        large, pose,

        10.0, 42,

        true,

        snapshot
    ));

    assert(snapshot.vertexCount == 2048);

    assert(snapshot.triangleCount == 2046);

    assert(std::abs(

        snapshot.totalTriangleArea -

        1023.0

    ) < 1e-3);

    std::cout << "PASS: Maximum vertex capacity\n";

    std::cout << "\n";
    std::cout << "===== CORRIDOR ADAPTER BENCHMARK =====\n";

    std::cout << "Vertices: "
              << snapshot.vertexCount << "\n";

    std::cout << "Triangles: "
              << snapshot.triangleCount << "\n";

    std::cout << "Total triangle area: "
              << snapshot.totalTriangleArea
              << " m2\n";

    std::cout << "Processing time: "
              << snapshot.processingMs
              << " ms\n";

    std::cout << "Snapshot memory: "
              << sizeof(f1::WorldCorridorSnapshot)
              << " bytes\n";

    // TEST 16: Triangle capacity overflow.

    invalid = mesh;

    invalid.indices.resize(

        (snapshot.kMaxTriangles + 1) * 3,

        0
    );

    assert(!adapter.build(

        invalid, pose,

        10.0, 42,

        true,

        snapshot
    ));

    assert(!snapshot.valid);

    std::cout << "\nPASS: Triangle capacity rejection\n";

    // TEST 17: Recovery after invalid input.

    assert(build());

    assert(snapshot.complete);
    assert(snapshot.triangleCount == 10);

    std::cout << "PASS: Snapshot recovery\n";

    std::cout
        << "\nPHASE 63.6.2 WORLD CORRIDOR VALIDATION PASSED\n";

    return 0;
}
