#include "LiDARConfig.h"

#include <iostream>
#include <iomanip>
#include <cassert>
#include <cmath>

int main()
{
    LiDARConfig config;
    std::string error;

    // 1. Load YAML configuration

    if (!config.loadFromYaml("config/lidar.yaml", error)) {
        std::cerr << "Configuration failed: "
                  << error << '\n';

        return 1;
    }

    std::cout << std::fixed << std::setprecision(6);

    std::cout << "\n=== LiDAR Configuration ===\n\n";

    std::cout << "Manufacturer: "
              << config.hardware.manufacturer << '\n';

    std::cout << "Model: "
              << config.hardware.model << '\n';

    std::cout << "Site: "
              << config.hardware.siteName << '\n';

    std::cout << "Vertical channels: "
              << config.scanning.verticalChannels << '\n';

    std::cout << "Horizontal samples: "
              << config.scanning.horizontalSamples << '\n';

    std::cout << "Total rays: "
              << config.scanning.rayCount() << '\n';

    std::cout << "Horizontal resolution: "
              << config.scanning.horizontalResolutionDeg()
              << " deg\n";

    std::cout << "Vertical resolution: "
              << config.scanning.verticalResolutionDeg()
              << " deg\n";

    std::cout << "Frequency: "
              << config.scanning.frequencyHz << " Hz\n";

    std::cout << "Scan period: "
              << config.scanning.scanPeriod() << " s\n";

    std::cout << "Minimum range: "
              << config.range.minM << " m\n";

    std::cout << "Maximum range: "
              << config.range.maxM << " m\n";

    // 2. Verify mathematical calculations

    assert(config.scanning.rayCount() == 32768);

    assert(std::abs(
        config.scanning.horizontalResolutionDeg()
        - 0.703125) < 1e-9);

    assert(std::abs(
        config.scanning.verticalResolutionDeg()
        - 45.0 / 63.0) < 1e-9);

    assert(std::abs(
        config.scanning.scanPeriod()
        - 0.1) < 1e-9);

    std::cout << "\nMathematical tests: PASSED\n";

    // 3. Verify invalid configurations

    LiDARConfig invalid = config;

    invalid.scanning.frequencyHz = 0.0;
    assert(!invalid.validate(error));

    invalid = config;
    invalid.scanning.verticalChannels = -1;
    assert(!invalid.validate(error));

    invalid = config;
    invalid.scanning.horizontalFovDeg = 400.0;
    assert(!invalid.validate(error));

    invalid = config;
    invalid.range.minM = 300.0;
    assert(!invalid.validate(error));

    invalid = config;
    invalid.noise.rangeStddevM = -0.01;
    assert(!invalid.validate(error));

    invalid = config;
    invalid.scanning.verticalChannels = 128;
    invalid.scanning.horizontalSamples = 4096;
    assert(!invalid.validate(error));

    std::cout << "Validation tests: PASSED\n";

    // 4. Verify failed loading preserves configuration

    assert(!config.loadFromYaml(
        "/nonexistent/lidar.yaml", error));

    assert(config.scanning.rayCount() == 32768);

    std::cout << "Configuration preservation: PASSED\n";

    std::cout << "\nALL LIDAR CONFIG TESTS PASSED\n";

    return 0;
}