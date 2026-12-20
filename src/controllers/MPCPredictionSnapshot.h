#pragma once

#include "../models/DynamicBicycleModel.h"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

struct MPCPredictionPoint
{
    double time = 0.0;

    double x = 0.0;
    double y = 0.0;
    double heading = 0.0;

    double vx = 0.0;
    double vy = 0.0;
    double yawRate = 0.0;
};

struct MPCPredictionReference
{
    double x = 0.0;
    double y = 0.0;
};

struct MPCPredictionSnapshot
{
    static constexpr std::size_t
        kMaxHorizon = 64;

    double timestamp = 0.0;

    double dt = 0.0;

    std::uint64_t sequence = 0;

    std::size_t stateCount = 0;

    std::size_t referenceCount = 0;

    std::size_t controlCount = 0;

    bool valid = false;

    std::array<
        MPCPredictionPoint,
        kMaxHorizon + 1
    > states{};

    std::array<
        MPCPredictionReference,
        kMaxHorizon + 1
    > references{};

    std::array<
        DynamicBicycleControl,
        kMaxHorizon
    > controls{};

    double duration() const
    {
        return stateCount > 1

            ? static_cast<double>(
                stateCount - 1
              ) * dt

            : 0.0;
    }

    double pathLength() const
    {
        double length = 0.0;

        for (std::size_t i = 1;
             i < stateCount;
             ++i) {

            length += std::hypot(

                states[i].x -
                states[i - 1].x,

                states[i].y -
                states[i - 1].y
            );
        }

        return length;
    }

    bool isFresh(
        double simulationTime,
        double maxAge = 0.25) const
    {
        const double age =
            simulationTime - timestamp;

        return valid &&

            std::isfinite(age) &&

            age >= -1e-9 &&

            age <= maxAge;
    }
};
