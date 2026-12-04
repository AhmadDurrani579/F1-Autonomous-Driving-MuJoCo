#pragma once

#include "MPCConfig.h"
#include "MPCCost.h"
#include "../models/DynamicBicycleModel.h"

#include <casadi/casadi.hpp>

#include <limits>
#include <vector>

struct DynamicMPCResult {
    bool success = false;

    DynamicBicycleControl control{0.0, 0.0};

    std::vector<DynamicBicycleState> predictedStates;
    std::vector<DynamicBicycleControl> predictedControls;

    double totalCost = 0.0;
};

class DynamicMPCOptimizer {
public:
    DynamicMPCOptimizer(
        const MPCConfig& config,
        const DynamicBicycleParameters& parameters
    );

    DynamicMPCResult solve(
        const DynamicBicycleState& initialState,
        const std::vector<MPCReference>& references,
        double previousSteering = 0.0,
        double measuredSteering =
            std::numeric_limits<double>::quiet_NaN(),
        double measuredSteeringRate =
            std::numeric_limits<double>::quiet_NaN()
    );

    void resetWarmStart() {
        previousControls_.clear();
    }

private:
    MPCConfig config_;
    DynamicBicycleParameters parameters_;

    casadi::Function solver_;

    std::vector<double> previousControls_;
};
