#include "LiDARSensor.h"
#include "LiDARConfig.h"

#include <mujoco/mujoco.h>

#include <iostream>
#include <iomanip>
#include <cassert>
#include <cmath>
#include <algorithm>
#include <limits>
#include <memory>

int main()
{
    std::cout << std::fixed << std::setprecision(6);

    std::cout << "\n=== LiDAR Acquisition Validation ===\n\n";

    // ========================================================
    // 1. Load MuJoCo model
    // ========================================================

    char modelError[1024] = {};

    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(
        mj_loadXML(
            "models/formula1_custom.xml",
            nullptr,
            modelError,
            sizeof(modelError)
        ),
        &mj_deleteModel
    );

    if (!model) {
        std::cerr << modelError << '\n';
        return 1;
    }

    std::unique_ptr<mjData, decltype(&mj_deleteData)> data(
        mj_makeData(model.get()),
        &mj_deleteData
    );

    if (!data) {
        std::cerr << "Failed to allocate MuJoCo data\n";
        return 1;
    }

    mj_forward(model.get(), data.get());

    std::cout << "MuJoCo model: LOADED\n";

    // ========================================================
    // 2. Load LiDAR configuration
    // ========================================================

    LiDARConfig config;
    std::string error;

    if (!config.loadFromYaml("config/lidar.yaml", error)) {
        std::cerr << error << '\n';
        return 1;
    }

    std::cout << "LiDAR configuration: LOADED\n";

    // ========================================================
    // 3. Initialize sensor
    // ========================================================

    LiDARSensor sensor;

    if (!sensor.initialize(model.get(), config, error)) {
        std::cerr << error << '\n';
        return 1;
    }

    assert(sensor.isInitialized());
    assert(sensor.rayCount() == 32768);
    assert(sensor.sampleCount() == 0);

    std::cout << "Sensor initialization: PASSED\n";

    // ========================================================
    // 4. Acquire first scan
    // ========================================================

    LiDARData measurement;

    if (!sensor.read(
            data.get(),
            data->time,
            measurement)) {

        std::cerr << sensor.lastError() << '\n';
        return 1;
    }

    assert(measurement.valid);
    assert(measurement.sequence == 1);
    assert(measurement.totalRays == 32768);
    assert(measurement.ranges.size() == 32768);
    assert(measurement.verticalChannels == 64);
    assert(measurement.horizontalSamples == 512);

    assert(measurement.validPoints ==
           measurement.points.size());

    assert(!measurement.points.empty());

    assert(measurement.frameId ==
           config.hardware.frameId);

    std::cout << "\nFirst scan acquisition: PASSED\n";

    // ========================================================
    // 5. Validate ranges
    // ========================================================

    std::size_t validRanges = 0;
    std::size_t invalidRanges = 0;

    double minimumRange =
        std::numeric_limits<double>::infinity();

    double maximumRange = 0.0;

    for (const float range : measurement.ranges) {

        if (range == -1.0f) {
            ++invalidRanges;
            continue;
        }

        assert(std::isfinite(range));
        assert(range >= config.range.minM);
        assert(range <= config.range.maxM);

        minimumRange = std::min(
            minimumRange,
            static_cast<double>(range)
        );

        maximumRange = std::max(
            maximumRange,
            static_cast<double>(range)
        );

        ++validRanges;
    }

    assert(validRanges + invalidRanges ==
           measurement.totalRays);

    assert(validRanges == measurement.validPoints);

    std::cout << "Range validation: PASSED\n";

    // ========================================================
    // 6. Validate XYZ coordinates
    // ========================================================

    double maximumReconstructionError = 0.0;

    for (const auto& point : measurement.points) {

        assert(std::isfinite(point.x));
        assert(std::isfinite(point.y));
        assert(std::isfinite(point.z));

        const double distance = std::sqrt(
            static_cast<double>(point.x) * point.x +
            static_cast<double>(point.y) * point.y +
            static_cast<double>(point.z) * point.z
        );

        const double reconstructionError =
            std::abs(distance - point.range);

        assert(reconstructionError < 0.0001);

        maximumReconstructionError = std::max(
            maximumReconstructionError,
            reconstructionError
        );
    }

    std::cout << "Point-cloud reconstruction: PASSED\n";

    // ========================================================
    // 7. Validate ring and column indexing
    // ========================================================

    for (const auto& point : measurement.points) {

        assert(point.ring < 64);
        assert(point.column < 512);

        const std::size_t index =
            static_cast<std::size_t>(point.ring) *
            measurement.horizontalSamples +
            point.column;

        assert(index < measurement.ranges.size());

        assert(measurement.ranges[index] ==
               point.range);
    }

    std::cout << "Ring and column indexing: PASSED\n";

    // ========================================================
    // 8. Print acquisition statistics
    // ========================================================

    const double validRatio =
        100.0 * measurement.validPoints /
        measurement.totalRays;

    std::cout << "\n=== Acquisition Statistics ===\n\n";

    std::cout << "Total rays: "
              << measurement.totalRays << '\n';

    std::cout << "Valid points: "
              << measurement.validPoints << '\n';

    std::cout << "Invalid returns: "
              << invalidRanges << '\n';

    std::cout << "Valid ratio: "
              << validRatio << " %\n";

    std::cout << "Minimum range: "
              << minimumRange << " m\n";

    std::cout << "Maximum range: "
              << maximumRange << " m\n";

    std::cout << "Maximum reconstruction error: "
              << maximumReconstructionError << " m\n";

    std::cout << "Acquisition time: "
              << measurement.acquisitionTimeMs
              << " ms\n";

    // ========================================================
    // 9. Validate repeated acquisition
    // ========================================================

    assert(sensor.read(
        data.get(),
        data->time,
        measurement
    ));

    assert(measurement.valid);
    assert(measurement.sequence == 2);
    assert(sensor.sampleCount() == 2);

    std::cout << "\nRepeated acquisition: PASSED\n";

    // ========================================================
    // 10. Validate failure handling
    // ========================================================

    assert(!sensor.read(
        nullptr,
        data->time,
        measurement
    ));

    assert(!measurement.valid);
    assert(sensor.sampleCount() == 2);

    std::cout << "Null data rejection: PASSED\n";

    assert(!sensor.read(
        data.get(),
        std::numeric_limits<double>::quiet_NaN(),
        measurement
    ));

    assert(!measurement.valid);
    assert(sensor.sampleCount() == 2);

    std::cout << "Invalid timestamp rejection: PASSED\n";

    // ========================================================
    // 11. Validate recovery
    // ========================================================

    assert(sensor.read(
        data.get(),
        data->time,
        measurement
    ));

    assert(measurement.valid);
    assert(measurement.sequence == 3);

    std::cout << "Acquisition recovery: PASSED\n";

    std::cout
        << "\nALL LIDAR ACQUISITION TESTS PASSED\n";

    return 0;
}