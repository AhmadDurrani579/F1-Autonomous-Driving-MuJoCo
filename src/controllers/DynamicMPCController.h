#pragma once

#include "DrivingController.h"
#include "DynamicMPCOptimizer.h"
#include "MPCTrackReference.h"

#include <cstddef>
#include <limits>
#include <string>

class DynamicMPCController final : public DrivingController {
public:
    explicit DynamicMPCController(
        const std::string& waypointFile
    );

    void update(
        const DynamicBicycleState& state,
        double simulationTime,
        double previousSteering,
        double measuredSteering,
        double measuredSteeringRate
    );

    void reset();

    void setTargetSpeed(double speed);

    double targetSpeed() const {
        return targetSpeed_;
    }

    DynamicBicycleControl latestControl() const {
        return latestControl_;
    }

    bool hasValidControl() const {
        return hasValidControl_;
    }

    double lastSolveMs() const {
        return lastSolveMs_;
    }

    double averageSolveMs() const {
        return solveCount_ > 0
            ? totalSolveMs_ / solveCount_
            : 0.0;
    }

    double maxSolveMs() const {
        return maxSolveMs_;
    }

    std::size_t solveCount() const {
        return solveCount_;
    }

    std::size_t failureCount() const {
        return failureCount_;
    }

    std::size_t deadlineMisses() const {
        return deadlineMisses_;
    }

    double computeSteering(
        const VehicleState& state
    ) override;

    double computeTargetSpeed(
        const VehicleState& state,
        double maximumSpeed
    ) const override;

    double crossTrackError(
        const VehicleState& state
    ) const override;

    std::string name() const override {
        return "Dynamic MPC";
    }

private:
    MPCConfig config_;
    DynamicBicycleParameters parameters_;

    MPCTrackReference trackReference_;
    DynamicMPCOptimizer optimizer_;

    DynamicBicycleControl latestControl_{0.0, 0.0};

    double targetSpeed_ = 4.0;
    bool hasValidControl_ = false;

    double lastSolveTime_ =
        -std::numeric_limits<double>::infinity();

    double lastSolveMs_ = 0.0;
    double totalSolveMs_ = 0.0;
    double maxSolveMs_ = 0.0;

    std::size_t solveCount_ = 0;
    std::size_t failureCount_ = 0;
    std::size_t deadlineMisses_ = 0;
};
