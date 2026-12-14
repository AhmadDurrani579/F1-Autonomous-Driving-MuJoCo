#include "LiDARSensor.h"
#include "LiDARConfig.h"

#include <mujoco/mujoco.h>

#include <iostream>
#include <iomanip>
#include <vector>
#include <algorithm>
#include <numeric>
#include <cmath>
#include <memory>
#include <chrono>

double percentile(
    const std::vector<double>& sortedValues,
    double p)
{
    const double index =
        p * (sortedValues.size() - 1);

    const std::size_t lower =
        static_cast<std::size_t>(
            std::floor(index)
        );

    const std::size_t upper =
        static_cast<std::size_t>(
            std::ceil(index)
        );

    const double fraction = index - lower;

    return sortedValues[lower] +
           fraction *
           (sortedValues[upper] -
            sortedValues[lower]);
}

int main()
{
    constexpr int warmupScans = 10;
    constexpr int benchmarkScans = 200;

    std::cout << std::fixed
              << std::setprecision(6);

    std::cout
        << "\n=== LiDAR Performance Benchmark ===\n\n";

    // ========================================================
    // Load MuJoCo model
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

    // ========================================================
    // Initialize LiDAR
    // ========================================================

    LiDARConfig config;
    std::string error;

    if (!config.loadFromYaml(
            "config/lidar.yaml", error)) {

        std::cerr << error << '\n';
        return 1;
    }

    LiDARSensor sensor;

    if (!sensor.initialize(
            model.get(), config, error)) {

        std::cerr << error << '\n';
        return 1;
    }

    LiDARData measurement;

    const double budgetMs =
        config.scanning.scanPeriod() * 1000.0;

    std::cout << "Rays per scan: "
              << sensor.rayCount() << '\n';

    std::cout << "Target frequency: "
              << sensor.frequency() << " Hz\n";

    std::cout << "Scan time budget: "
              << budgetMs << " ms\n";

    // ========================================================
    // Warm-up
    // ========================================================

    for (int i = 0; i < warmupScans; ++i) {

        if (!sensor.read(
                data.get(),
                data->time,
                measurement)) {

            std::cerr << sensor.lastError() << '\n';
            return 1;
        }
    }

    std::cout << "Warm-up scans: "
              << warmupScans << '\n';

    // ========================================================
    // Performance measurement
    // ========================================================

    std::vector<double> acquisitionTimes;

    acquisitionTimes.reserve(benchmarkScans);

    std::size_t totalValidPoints = 0;
    std::size_t overBudgetScans = 0;

    const auto benchmarkStart =
        std::chrono::steady_clock::now();

    for (int i = 0; i < benchmarkScans; ++i) {

        if (!sensor.read(
                data.get(),
                data->time,
                measurement)) {

            std::cerr << sensor.lastError() << '\n';
            return 1;
        }

        const double elapsed =
            measurement.acquisitionTimeMs;

        acquisitionTimes.push_back(elapsed);

        totalValidPoints +=
            measurement.validPoints;

        if (elapsed > budgetMs) {
            ++overBudgetScans;
        }
    }

    const auto benchmarkEnd =
        std::chrono::steady_clock::now();

    const double totalWallTime =
        std::chrono::duration<double>(
            benchmarkEnd - benchmarkStart
        ).count();

    // ========================================================
    // Statistical analysis
    // ========================================================

    const double totalTime = std::accumulate(
        acquisitionTimes.begin(),
        acquisitionTimes.end(),
        0.0
    );

    const double mean =
        totalTime / acquisitionTimes.size();

    double variance = 0.0;

    for (const double value : acquisitionTimes) {

        const double difference = value - mean;

        variance += difference * difference;
    }

    variance /= acquisitionTimes.size();

    const double standardDeviation =
        std::sqrt(variance);

    std::sort(
        acquisitionTimes.begin(),
        acquisitionTimes.end()
    );

    const double minimum =
        acquisitionTimes.front();

    const double maximum =
        acquisitionTimes.back();

    const double median =
        percentile(acquisitionTimes, 0.50);

    const double p95 =
        percentile(acquisitionTimes, 0.95);

    const double p99 =
        percentile(acquisitionTimes, 0.99);

    const double throughput =
        benchmarkScans / totalWallTime;

    const double budgetUtilization =
        100.0 * mean / budgetMs;

    const double raysPerSecond =
        throughput * sensor.rayCount();

    // ========================================================
    // Results
    // ========================================================

    std::cout
        << "\n=== Performance Results ===\n\n";

    std::cout << "Benchmark scans: "
              << benchmarkScans << '\n';

    std::cout << "Total wall time: "
              << totalWallTime << " s\n";

    std::cout << "Minimum latency: "
              << minimum << " ms\n";

    std::cout << "Maximum latency: "
              << maximum << " ms\n";

    std::cout << "Mean latency: "
              << mean << " ms\n";

    std::cout << "Median latency: "
              << median << " ms\n";

    std::cout << "P95 latency: "
              << p95 << " ms\n";

    std::cout << "P99 latency: "
              << p99 << " ms\n";

    std::cout << "Standard deviation: "
              << standardDeviation << " ms\n";

    std::cout << "Standalone throughput: "
              << throughput << " Hz\n";

    std::cout << "Rays per second: "
              << raysPerSecond << '\n';

    std::cout << "Average valid points: "
              << static_cast<double>(
                     totalValidPoints
                 ) / benchmarkScans
              << '\n';

    std::cout << "Mean budget utilization: "
              << budgetUtilization << " %\n";

    std::cout << "Scans exceeding time budget: "
              << overBudgetScans
              << " / "
              << benchmarkScans << '\n';

    if (overBudgetScans == 0) {

        std::cout
            << "\nSTANDALONE LATENCY TARGET PASSED\n";
    }
    else {

        std::cout
            << "\nSTANDALONE LATENCY TARGET NOT MET\n";
    }

    return overBudgetScans == 0 ? 0 : 1;
}