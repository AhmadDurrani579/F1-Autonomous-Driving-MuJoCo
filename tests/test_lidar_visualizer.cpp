#include "LiDARVisualizer.h"

#include <cassert>
#include <cmath>
#include <cstdio>

constexpr double EPSILON = 1e-5;

bool approximatelyEqual(
    double actual,
    double expected)
{
    return std::abs(actual - expected) < EPSILON;
}

// ==============================================
// Generate a controlled LiDAR measurement
// ==============================================

LiDARData createMeasurement()
{
    LiDARData measurement;

    measurement.timestamp = 1.0;
    measurement.sequence = 1;
    measurement.valid = true;

    measurement.verticalChannels = 1;
    measurement.horizontalSamples = 1;

    measurement.totalRays = 1;
    measurement.validPoints = 1;

    LiDARPoint point;

    point.x = 10.0f;
    point.y = 0.0f;
    point.z = 0.0f;
    point.range = 10.0f;

    measurement.points.push_back(point);
    measurement.ranges.push_back(10.0f);

    return measurement;
}

int main()
{
    std::printf(
        "=== LiDAR Visualizer Validation ===\n"
    );

    LiDARConfig config;
    LiDARVisualizer visualizer;

    assert(visualizer.initialize(config));

    std::printf(
        "Initialization: PASSED\n"
    );

    const LiDARData measurement =
        createMeasurement();

    LiDARScanPose pose;

    pose.valid = true;
    pose.timestamp = measurement.timestamp;

    // ==========================================
    // Test 1: Identity transformation
    // ==========================================

    assert(visualizer.update(measurement, pose));

    assert(visualizer.pointCount() == 1);

    {
        const auto& point =
            visualizer.renderPoints().front();

        assert(approximatelyEqual(point.x, 10.0));
        assert(approximatelyEqual(point.y, 0.0));
        assert(approximatelyEqual(point.z, 0.0));
    }

    std::printf(
        "Identity transformation: PASSED\n"
    );

    // ==========================================
    // Test 2: Translation
    // ==========================================

    pose.position = {100.0, 50.0, 2.0};

    assert(visualizer.update(measurement, pose));

    {
        const auto& point =
            visualizer.renderPoints().front();

        assert(approximatelyEqual(point.x, 110.0));
        assert(approximatelyEqual(point.y, 50.0));
        assert(approximatelyEqual(point.z, 2.0));
    }

    std::printf(
        "Translation: PASSED\n"
    );

    // ==========================================
    // Test 3: 90-degree yaw rotation
    // ==========================================

    pose.position = {0.0, 0.0, 0.0};

    pose.rotation = {
         0.0, -1.0, 0.0,
         1.0,  0.0, 0.0,
         0.0,  0.0, 1.0
    };

    assert(visualizer.update(measurement, pose));

    {
        const auto& point =
            visualizer.renderPoints().front();

        assert(approximatelyEqual(point.x, 0.0));
        assert(approximatelyEqual(point.y, 10.0));
        assert(approximatelyEqual(point.z, 0.0));
    }

    std::printf(
        "90-degree yaw rotation: PASSED\n"
    );

    // ==========================================
    // Test 4: Rotation and translation
    // ==========================================

    pose.position = {100.0, 50.0, 2.0};

    assert(visualizer.update(measurement, pose));

    {
        const auto& point =
            visualizer.renderPoints().front();

        assert(approximatelyEqual(point.x, 100.0));
        assert(approximatelyEqual(point.y, 60.0));
        assert(approximatelyEqual(point.z, 2.0));
    }

    std::printf(
        "Combined rotation and translation: PASSED\n"
    );

    // ==========================================
    // Test 5: Range colour mapping
    // ==========================================

    visualizer.setColorMode(
        LiDARColorMode::Range
    );

    assert(visualizer.update(measurement, pose));

    {
        const auto& color =
            visualizer.renderPoints().front().color;

        const double normalizedRange =
            (10.0 - 0.5) / (200.0 - 0.5);

        assert(approximatelyEqual(color[0], 1.0));

        assert(approximatelyEqual(
            color[1],
            4.0 * normalizedRange
        ));

        assert(approximatelyEqual(color[2], 0.0));
        assert(approximatelyEqual(color[3], 1.0));
    }

    std::printf(
        "Range colour mapping: PASSED\n"
    );

    // ==========================================
    // Test 6: Height colour mapping
    // ==========================================

    visualizer.setColorMode(
        LiDARColorMode::Height
    );

    assert(visualizer.update(measurement, pose));

    {
        const auto& color =
            visualizer.renderPoints().front().color;

        assert(approximatelyEqual(
            color[0], 2.0 / 3.0
        ));

        assert(approximatelyEqual(color[1], 1.0));
        assert(approximatelyEqual(color[2], 0.0));
        assert(approximatelyEqual(color[3], 1.0));
    }

    std::printf(
        "Height colour mapping: PASSED\n"
    );

    // ==========================================
    // Test 7: Timestamp mismatch rejection
    // ==========================================

    pose.timestamp = 1.1;

    assert(!visualizer.update(measurement, pose));

    assert(visualizer.pointCount() == 0);

    std::printf(
        "Timestamp mismatch rejection: PASSED\n"
    );

    // ==========================================
    // Test 8: Invalid pose rejection
    // ==========================================

    pose.timestamp = measurement.timestamp;
    pose.valid = false;

    assert(!visualizer.update(measurement, pose));

    std::printf(
        "Invalid pose rejection: PASSED\n"
    );

    // ==========================================
    // Test 9: Acquisition recovery
    // ==========================================

    pose.valid = true;

    assert(visualizer.update(measurement, pose));
    assert(visualizer.pointCount() == 1);

    std::printf(
        "Acquisition recovery: PASSED\n"
    );

    // ==========================================
    // Test 10: Visualization controls
    // ==========================================

    visualizer.setEnabled(false);
    assert(!visualizer.isEnabled());

    visualizer.setEnabled(true);
    assert(visualizer.isEnabled());

    visualizer.setPointSize(3.0f);

    assert(approximatelyEqual(
        visualizer.pointSize(), 3.0
    ));

    visualizer.setPointSize(100.0f);

    assert(approximatelyEqual(
        visualizer.pointSize(), 5.0
    ));

    visualizer.setPointSize(-10.0f);

    assert(approximatelyEqual(
        visualizer.pointSize(), 1.0
    ));

    std::printf(
        "Visualization controls: PASSED\n"
    );

    // ==========================================
    // Test 11: Scan metadata
    // ==========================================

    assert(
        visualizer.sequence() ==
        measurement.sequence
    );

    assert(approximatelyEqual(
        visualizer.timestamp(),
        measurement.timestamp
    ));

    std::printf(
        "Scan metadata: PASSED\n"
    );

    // ==========================================
    // Test 12: Reset
    // ==========================================

    visualizer.reset();

    assert(visualizer.pointCount() == 0);
    assert(visualizer.sequence() == 0);
    assert(!visualizer.isEnabled());

    std::printf(
        "Reset: PASSED\n"
    );

    std::printf(
        "\nALL LIDAR VISUALIZER TESTS PASSED\n"
    );

    return 0;
}