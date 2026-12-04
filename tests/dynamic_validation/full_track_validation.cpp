#include "../../src/models/DynamicBicycleModel.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

struct Sample {
    double t = 0.0;
    double vx = 0.0;
    double vy = 0.0;
    double yaw = 0.0;
    double steering = 0.0;
    double cte = 0.0;
};

struct Metrics {
    double vySquared = 0.0;
    double yawSquared = 0.0;
    double kinematicYawSquared = 0.0;
    double maxVyError = 0.0;
    double maxYawError = 0.0;
    int count = 0;

    void add(double vyError, double yawError,
             double kinematicYawError) {
        vySquared += vyError * vyError;
        yawSquared += yawError * yawError;
        kinematicYawSquared +=
            kinematicYawError * kinematicYawError;

        maxVyError = std::max(maxVyError, std::abs(vyError));
        maxYawError = std::max(maxYawError, std::abs(yawError));
        ++count;
    }

    double rmse(double sum) const {
        return count > 0
            ? std::sqrt(sum / count)
            : std::numeric_limits<double>::quiet_NaN();
    }
};

std::vector<Sample> loadCSV(const std::string& path) {
    std::ifstream file(path);

    if (!file) {
        throw std::runtime_error("Cannot open: " + path);
    }

    std::string line;
    std::getline(file, line);

    std::vector<Sample> samples;

    while (std::getline(file, line)) {
        if (line.empty()) continue;

        std::stringstream ss(line);
        std::string value;
        std::vector<double> fields;

        while (std::getline(ss, value, ',')) {
            fields.push_back(std::stod(value));
        }

        if (fields.size() != 6) {
            throw std::runtime_error(
                "Expected six replay CSV columns"
            );
        }

        Sample s;
        s.t = fields[0];
        s.vx = fields[1];
        s.vy = fields[2];
        s.yaw = fields[3];
        s.steering = fields[4];
        s.cte = fields[5];

        if (!samples.empty() && s.t <= samples.back().t) {
            throw std::runtime_error(
                "Replay timestamps must increase"
            );
        }

        samples.push_back(s);
    }

    return samples;
}

int main(int argc, char** argv) {
    try {
        const std::string input = argc > 1
            ? argv[1]
            : "logs/dynamic_bicycle_replay.csv";

        const auto samples = loadCSV(input);

        if (samples.size() < 200) {
            throw std::runtime_error(
                "Not enough replay samples"
            );
        }

        DynamicBicycleParameters p;
        p.mass = 746.0;
        p.yawInertia = 2083.158;
        p.frontAxleDistance = 1.804826;
        p.rearAxleDistance = 1.795174;
        p.frontCorneringStiffness = 389772.37;
        p.rearCorneringStiffness = 265073.09;

        DynamicBicycleModel model(p);

        const std::vector<double> horizons = {
            0.1, 0.5, 1.0
        };

        std::ofstream details(
            "logs/dynamic_full_track_predictions_stress.csv"
        );

        if (!details) {
            throw std::runtime_error(
                "Cannot create prediction CSV"
            );
        }

        details << std::setprecision(10);

        details
            << "start_time_s,horizon_s,target_time_s,"
            << "actual_vy_mps,pred_vy_mps,"
            << "actual_yaw_rad_s,pred_yaw_rad_s,"
            << "kinematic_yaw_rad_s,"
            << "vy_error_mps,yaw_error_rad_s,"
            << "cte_at_start_m\n";

        std::cout << "\nF1 FULL-TRACK DYNAMIC VALIDATION\n";
        std::cout << "====================================\n";
        std::cout << "Samples: " << samples.size() << '\n';
        std::cout << "Start: " << samples.front().t << " s\n";
        std::cout << "End: " << samples.back().t << " s\n";

        std::ofstream summary(
            "logs/dynamic_full_track_summary_stress.csv"
        );

        summary
            << "horizon_s,samples,vy_rmse_mps,"
            << "yaw_rmse_rad_s,kinematic_yaw_rmse_rad_s,"
            << "max_vy_error_mps,max_yaw_error_rad_s\n";

        for (double horizon : horizons) {
            Metrics metrics;

            for (std::size_t i = 0; i < samples.size(); i += 10) {
                const auto& initial = samples[i];

                if (initial.vx < 4.0) continue;

                // Stress test: include all steering angles
                // and sideslip values at valid forward speeds.
                // Original calibration limits intentionally removed.

                const double targetTime =
                    initial.t + horizon;

                const auto it = std::lower_bound(
                    samples.begin(),
                    samples.end(),
                    targetTime,
                    [](const Sample& s, double t) {
                        return s.t < t;
                    }
                );

                if (it == samples.end()) continue;

                const std::size_t endIndex =
                    static_cast<std::size_t>(
                        it - samples.begin()
                    );

                if (std::abs(samples[endIndex].t - targetTime)
                    > 0.006) {
                    continue;
                }

                DynamicBicycleState state;
                state.vx = initial.vx;
                state.vy = initial.vy;
                state.yawRate = initial.yaw;

                bool valid = true;

                for (std::size_t j = i; j < endIndex; ++j) {
                    const double dt =
                        samples[j + 1].t - samples[j].t;

                    if (dt <= 0.0 || dt > 0.03) {
                        valid = false;
                        break;
                    }

                    DynamicBicycleControl control;
                    control.steering = samples[j].steering;

                    // Estimate longitudinal acceleration
                    // from measured forward velocity.
                    control.acceleration =
                        (samples[j + 1].vx - samples[j].vx) / dt;

                    state = model.predict(state, control, dt);

                    if (!std::isfinite(state.vy) ||
                        !std::isfinite(state.yawRate) ||
                        !std::isfinite(state.vx)) {
                        valid = false;
                        break;
                    }
                }

                if (!valid) continue;

                const auto& actual = samples[endIndex];

                const double vyError =
                    state.vy - actual.vy;

                const double yawError =
                    state.yawRate - actual.yaw;

                // Instantaneous kinematic yaw relation
                // evaluated using the target-time input.
                // This is a reference comparison, not a
                // full kinematic rollout.
                const double kinematicYaw =
                    actual.vx / (
                        p.frontAxleDistance +
                        p.rearAxleDistance
                    ) * std::tan(actual.steering);

                const double kinematicError =
                    kinematicYaw - actual.yaw;

                metrics.add(
                    vyError,
                    yawError,
                    kinematicError
                );

                details
                    << initial.t << ','
                    << horizon << ','
                    << actual.t << ','
                    << actual.vy << ','
                    << state.vy << ','
                    << actual.yaw << ','
                    << state.yawRate << ','
                    << kinematicYaw << ','
                    << vyError << ','
                    << yawError << ','
                    << initial.cte << '\n';
            }

            std::cout
                << "\nHorizon: " << horizon << " s\n"
                << "Samples: " << metrics.count << '\n'
                << "Dynamic vy RMSE: "
                << metrics.rmse(metrics.vySquared)
                << " m/s\n"
                << "Dynamic yaw RMSE: "
                << metrics.rmse(metrics.yawSquared)
                << " rad/s\n"
                << "Kinematic yaw RMSE: "
                << metrics.rmse(metrics.kinematicYawSquared)
                << " rad/s\n";

            summary
                << horizon << ','
                << metrics.count << ','
                << metrics.rmse(metrics.vySquared) << ','
                << metrics.rmse(metrics.yawSquared) << ','
                << metrics.rmse(metrics.kinematicYawSquared) << ','
                << metrics.maxVyError << ','
                << metrics.maxYawError << '\n';
        }

        std::cout
            << "\nSaved:\n"
            << "logs/dynamic_full_track_predictions_stress.csv\n"
            << "logs/dynamic_full_track_summary_stress.csv\n";

    } catch (const std::exception& e) {
        std::cerr << "ERROR: " << e.what() << '\n';
        return 1;
    }

    return 0;
}
