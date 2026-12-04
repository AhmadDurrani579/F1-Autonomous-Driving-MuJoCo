#include "../../src/models/DynamicBicycleModel.h"

#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

struct Sample {
    double t, vx, vy, yaw, steer, cte, x, y, heading;
};

std::vector<Sample> load(const std::string& filename) {
    std::ifstream file(filename);
    if (!file) throw std::runtime_error("Cannot open input CSV");

    std::string line;
    std::getline(file, line); // Header

    std::vector<Sample> data;

    while (std::getline(file, line)) {
        if (line.empty()) continue;

        std::stringstream ss(line);
        std::string field;
        double v[9];

        for (double& value : v) {
            if (!std::getline(ss, field, ','))
                throw std::runtime_error("Incomplete CSV row");
            value = std::stod(field);
            if (!std::isfinite(value))
                throw std::runtime_error("Nonfinite CSV value");
        }

        Sample s{v[0], v[1], v[2], v[3], v[4],
                 v[5], v[6], v[7], v[8]};

        if (!data.empty() && s.t <= data.back().t)
            throw std::runtime_error("Invalid timestamp order");

        data.push_back(s);
    }

    return data;
}

int main() {
    try {
        auto data = load("logs/dynamic_bicycle_pose_replay.csv");

        DynamicBicycleParameters p;
        p.mass = 746.0;
        p.yawInertia = 2083.158;
        p.frontAxleDistance = 1.804826;
        p.rearAxleDistance = 1.795174;
        p.frontCorneringStiffness = 389772.37;
        p.rearCorneringStiffness = 265073.09;

        DynamicBicycleModel model(p);

        std::ofstream out(
            "logs/dynamic_track_overlay.csv"
        );

        if (!out)
            throw std::runtime_error("Cannot write output CSV");

        out << std::setprecision(12);
        out << "segment,start_time_s,time_s,"
               "actual_x_m,actual_y_m,"
               "pred_x_m,pred_y_m,"
               "actual_heading_rad,pred_heading_rad,"
               "speed_mps,steering_rad,cte_m\n";

        int segments = 0;
        int skipped = 0;
        double positionErrorSquared = 0.0;
        double maxPositionError = 0.0;
        int completed = 0;

        // New 1-second prediction every 0.5 seconds.
        for (size_t i = 0; i < data.size(); i += 50) {
            const auto& start = data[i];

            if (start.vx < 4.0) continue;

            DynamicBicycleState state;
            state.x = start.x;
            state.y = start.y;
            state.heading = start.heading;
            state.vx = start.vx;
            state.vy = start.vy;
            state.yawRate = start.yaw;

            const int segment = segments++;
            const double endTime = start.t + 1.0;
            bool valid = true;
            double finalError = 0.0;
            double finalTime = start.t;

            for (size_t j = i; j < data.size(); ++j) {
                const auto& actual = data[j];

                if (actual.t > endTime + 0.0001) break;

                out << segment << ',' << start.t << ','
                    << actual.t << ','
                    << actual.x << ',' << actual.y << ','
                    << state.x << ',' << state.y << ','
                    << actual.heading << ','
                    << state.heading << ','
                    << actual.vx << ','
                    << actual.steer << ','
                    << actual.cte << '\n';

                finalError = std::hypot(
                    state.x - actual.x,
                    state.y - actual.y
                );
                finalTime = actual.t;

                if (j + 1 >= data.size()) break;
                if (data[j + 1].t > endTime + 0.0001) break;

                const double dt = data[j + 1].t - actual.t;

                if (dt <= 0.0 || dt > 0.03) {
                    valid = false;
                    break;
                }

                DynamicBicycleControl control;
                control.steering = actual.steer;

                // Offline replay: uses recorded future
                // longitudinal velocity changes.
                control.acceleration =
                    (data[j + 1].vx - actual.vx) / dt;

                try {
                    state = model.predict(state, control, dt);
                } catch (const std::exception&) {
                    valid = false;
                    break;
                }

                if (!std::isfinite(state.x) ||
                    !std::isfinite(state.y) ||
                    !std::isfinite(state.heading)) {
                    valid = false;
                    break;
                }
            }

            if (valid && finalTime >= endTime - 0.02) {
                positionErrorSquared += finalError * finalError;
                if (finalError > maxPositionError)
                    maxPositionError = finalError;
                ++completed;
            } else {
                ++skipped;
            }
        }

        std::cout << "\nDYNAMIC TRACK OVERLAY COMPLETE\n";
        std::cout << "Segments started: " << segments << '\n';
        std::cout << "Completed 1-second segments: "
                  << completed << '\n';
        std::cout << "Incomplete segments: " << skipped << '\n';

        if (completed > 0) {
            std::cout << "1-second position RMSE: "
                      << std::sqrt(positionErrorSquared / completed)
                      << " m\n";
            std::cout << "Maximum final position error: "
                      << maxPositionError << " m\n";
        }

        std::cout << "Output: logs/dynamic_track_overlay.csv\n";

    } catch (const std::exception& e) {
        std::cerr << "ERROR: " << e.what() << '\n';
        return 1;
    }

    return 0;
}
