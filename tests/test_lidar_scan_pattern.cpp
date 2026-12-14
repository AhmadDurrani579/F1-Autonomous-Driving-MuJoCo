#include "LiDARConfig.h"
#include "LiDARScanPattern.h"

#include <iostream>
#include <iomanip>
#include <cassert>
#include <cmath>
#include <algorithm>

constexpr double PI = 3.14159265358979323846;
constexpr double EPSILON = 1e-9;

int main()
{
    LiDARConfig config;
    std::string error;

    if (!config.loadFromYaml("config/lidar.yaml", error)) {
        std::cerr << error << '\n';
        return 1;
    }

    LiDARScanPattern pattern;

    if (!pattern.initialize(config.scanning, error)) {
        std::cerr << error << '\n';
        return 1;
    }

    std::cout << std::fixed << std::setprecision(9);

    std::cout << "\n=== LiDAR Scan Pattern Validation ===\n\n";

    // ========================================================
    // Test 1: Initialization and dimensions
    // ========================================================

    assert(pattern.isInitialized());
    assert(pattern.verticalChannels() == 64);
    assert(pattern.horizontalSamples() == 512);
    assert(pattern.rayCount() == 32768);

    std::cout << "Vertical channels: "
              << pattern.verticalChannels() << '\n';

    std::cout << "Horizontal samples: "
              << pattern.horizontalSamples() << '\n';

    std::cout << "Total rays: "
              << pattern.rayCount() << '\n';

    std::cout << "Initialization test: PASSED\n\n";

    // ========================================================
    // Test 2: Angular boundaries
    // ========================================================

    const auto& azimuth = pattern.azimuthAngles();
    const auto& elevation = pattern.elevationAngles();

    assert(azimuth.size() == 512);
    assert(elevation.size() == 64);

    assert(std::abs(azimuth.front()) < EPSILON);

    assert(std::abs(
        azimuth.back() -
        359.296875 * PI / 180.0) < EPSILON);

    assert(std::abs(
        elevation.front() -
        (-22.5 * PI / 180.0)) < EPSILON);

    assert(std::abs(
        elevation.back() -
        (22.5 * PI / 180.0)) < EPSILON);

    std::cout << "First azimuth: "
              << azimuth.front() * 180.0 / PI
              << " deg\n";

    std::cout << "Last azimuth: "
              << azimuth.back() * 180.0 / PI
              << " deg\n";

    std::cout << "Minimum elevation: "
              << elevation.front() * 180.0 / PI
              << " deg\n";

    std::cout << "Maximum elevation: "
              << elevation.back() * 180.0 / PI
              << " deg\n";

    std::cout << "Angular boundary tests: PASSED\n\n";

    // ========================================================
    // Test 3: Unit vector validation
    // ========================================================

    const auto& directions = pattern.directions();

    double maxNormError = 0.0;

    for (const auto& direction : directions) {

        const double magnitude = std::sqrt(
            direction.x * direction.x +
            direction.y * direction.y +
            direction.z * direction.z
        );

        const double normError =
            std::abs(magnitude - 1.0);

        assert(std::isfinite(magnitude));
        assert(normError < EPSILON);

        maxNormError =
            std::max(maxNormError, normError);
    }

    std::cout << "Validated unit vectors: "
              << directions.size() << '\n';

    std::cout << std::scientific;

    std::cout << "Maximum norm error: "
              << maxNormError << '\n';

    std::cout << std::fixed;

    std::cout << "Unit vector tests: PASSED\n\n";

    // ========================================================
    // Test 4: Cardinal directions
    // ========================================================

    const double horizontal =
        std::cos(-22.5 * PI / 180.0);

    const double z =
        std::sin(-22.5 * PI / 180.0);

    auto checkDirection = [&](std::size_t index,
                              double expectedX,
                              double expectedY,
                              double expectedZ) {

        const auto& direction = directions[index];

        assert(std::abs(
            direction.x - expectedX) < EPSILON);

        assert(std::abs(
            direction.y - expectedY) < EPSILON);

        assert(std::abs(
            direction.z - expectedZ) < EPSILON);

        std::cout << "Index " << index << ": "
                  << direction.x << ", "
                  << direction.y << ", "
                  << direction.z << '\n';
    };

    checkDirection(0, horizontal, 0.0, z);

    checkDirection(128, 0.0, horizontal, z);

    checkDirection(256, -horizontal, 0.0, z);

    checkDirection(384, 0.0, -horizontal, z);

    std::cout << "Cardinal direction tests: PASSED\n\n";

    // ========================================================
    // Test 5: Ring and column indexing
    // ========================================================

    for (std::size_t ring = 0;
         ring < elevation.size();
         ++ring) {

        for (std::size_t column = 0;
             column < azimuth.size();
             ++column) {

            const std::size_t index =
                ring * azimuth.size() + column;

            const auto& direction = directions[index];

            const double expectedX =
                std::cos(elevation[ring]) *
                std::cos(azimuth[column]);

            const double expectedY =
                std::cos(elevation[ring]) *
                std::sin(azimuth[column]);

            const double expectedZ =
                std::sin(elevation[ring]);

            assert(std::abs(
                direction.x - expectedX) < EPSILON);

            assert(std::abs(
                direction.y - expectedY) < EPSILON);

            assert(std::abs(
                direction.z - expectedZ) < EPSILON);
        }
    }

    std::cout << "Ring and column indexing: PASSED\n";

    // ========================================================
    // Test 6: Invalid configuration
    // ========================================================

    LiDARScanningConfig invalid = config.scanning;

    invalid.verticalChannels = 0;

    assert(!pattern.initialize(invalid, error));
    assert(!pattern.isInitialized());
    assert(pattern.rayCount() == 0);

    std::cout << "Invalid configuration test: PASSED\n";

    // ========================================================
    // Test 7: Reinitialization
    // ========================================================

    assert(pattern.initialize(config.scanning, error));
    assert(pattern.isInitialized());
    assert(pattern.rayCount() == 32768);

    std::cout << "Reinitialization test: PASSED\n";

    // ========================================================
    // Test 8: Reset
    // ========================================================

    pattern.reset();

    assert(!pattern.isInitialized());
    assert(pattern.rayCount() == 0);
    assert(pattern.directions().empty());
    assert(pattern.azimuthAngles().empty());
    assert(pattern.elevationAngles().empty());

    std::cout << "Reset test: PASSED\n";

    std::cout
        << "\nALL LIDAR SCAN PATTERN TESTS PASSED\n";

    return 0;
}