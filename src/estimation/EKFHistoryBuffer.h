#pragma once

#include "StateEstimator.h"

#include <array>
#include <cmath>
#include <cstddef>
#include <limits>

namespace estimation {

class EKFHistoryBuffer {

public:

    static constexpr std::size_t Capacity = 1000;

    enum Channel : std::size_t {

        PositionX,
        PositionY,
        Heading,
        VelocityX,
        VelocityY,
        Speed,

        GroundTruthX,
        GroundTruthY,
        GroundTruthYaw,
        GroundTruthVx,
        GroundTruthVy,

        PositionError,
        HeadingError,
        VelocityXError,
        VelocityYError,

        BiasAx,
        BiasAy,
        BiasGz,

        SigmaX,
        SigmaY,
        SigmaYaw,
        SigmaVx,
        SigmaVy,

        InnovationFL,
        InnovationFR,

        NISFL,
        NISFR,

        ChannelCount
    };

    struct Snapshot {

        std::array<double, Capacity> timestamps{};

        std::array<
            std::array<double, Capacity>,
            ChannelCount
        > values{};

        std::size_t count = 0;
    };


    void clear()
    {
        head_ = 0;
        count_ = 0;

        lastSequence_ = 0;
        lastTimestamp_ = -1.0;

        aligned_ = false;

        initialGTX_ = 0.0;
        initialGTY_ = 0.0;
        initialGTYaw_ = 0.0;

        initialEKFX_ = 0.0;
        initialEKFY_ = 0.0;
        initialEKFYaw_ = 0.0;
    }


    bool push(
        const StateEstimator& estimator,
        const GroundTruthData& gt)
    {
        if (!estimator.outputUpdated())
            return false;

        const auto& state =
            estimator.latestOutput();

        if (!state.valid ||
            !state.allFinite())
            return false;

        if (count_ > 0 &&
            (state.timestamp < lastTimestamp_ ||
             (state.sequence == 1 &&
              lastSequence_ > 1))) {

            clear();
        }

        if (count_ > 0 &&
            state.sequence <= lastSequence_)
            return false;

        const double nan =
            std::numeric_limits<double>::quiet_NaN();

        const auto index = head_;

        timestamps_[index] = state.timestamp;

        for (auto& channel : values_) {

            channel[index] = nan;
        }

        values_[PositionX][index] = state.x();
        values_[PositionY][index] = state.y();

        values_[Heading][index] = state.yaw();

        values_[VelocityX][index] = state.vx();
        values_[VelocityY][index] = state.vy();

        values_[Speed][index] = state.speed();

        values_[BiasAx][index] = state.biasAx();
        values_[BiasAy][index] = state.biasAy();
        values_[BiasGz][index] = state.biasGz();

        values_[SigmaX][index] =
            standardDeviation(state.covariance(0, 0));

        values_[SigmaY][index] =
            standardDeviation(state.covariance(1, 1));

        values_[SigmaYaw][index] =
            standardDeviation(state.covariance(2, 2));

        values_[SigmaVx][index] =
            standardDeviation(state.covariance(3, 3));

        values_[SigmaVy][index] =
            standardDeviation(state.covariance(4, 4));


        // Ground truth is used for evaluation ONLY.

        const bool gtValid =
            gt.stateValid &&
            std::abs(
                gt.timestamp - state.timestamp
            ) <= estimator.config()
                    .timing.timestampTolerance &&
            std::isfinite(gt.position.x) &&
            std::isfinite(gt.position.y) &&
            std::isfinite(gt.orientation.z) &&
            std::isfinite(gt.linearVelocity.x) &&
            std::isfinite(gt.linearVelocity.y);

        if (gtValid) {

            if (!aligned_) {

                initialGTX_ = gt.position.x;
                initialGTY_ = gt.position.y;
                initialGTYaw_ = gt.orientation.z;

                initialEKFX_ = state.x();
                initialEKFY_ = state.y();
                initialEKFYaw_ = state.yaw();

                aligned_ = true;
            }

            const double rotation =
                initialEKFYaw_ - initialGTYaw_;

            const double dx =
                gt.position.x - initialGTX_;

            const double dy =
                gt.position.y - initialGTY_;

            const double gx =
                initialEKFX_ +
                std::cos(rotation) * dx -
                std::sin(rotation) * dy;

            const double gy =
                initialEKFY_ +
                std::sin(rotation) * dx +
                std::cos(rotation) * dy;

            const double gyaw =
                wrapAngle(
                    gt.orientation.z + rotation
                );

            values_[GroundTruthX][index] = gx;
            values_[GroundTruthY][index] = gy;

            values_[GroundTruthYaw][index] = gyaw;

            values_[GroundTruthVx][index] =
                gt.linearVelocity.x;

            values_[GroundTruthVy][index] =
                gt.linearVelocity.y;

            values_[PositionError][index] =
                std::hypot(
                    state.x() - gx,
                    state.y() - gy
                );

            values_[HeadingError][index] =
                wrapAngle(state.yaw() - gyaw);

            values_[VelocityXError][index] =
                state.vx() - gt.linearVelocity.x;

            values_[VelocityYError][index] =
                state.vy() - gt.linearVelocity.y;
        }


        // Wheel innovation diagnostics.

        const auto& diagnostics =
            estimator.wheelDiagnostics();

        if (diagnostics[0].valid) {

            values_[InnovationFL][index] =
                diagnostics[0].innovation;

            values_[NISFL][index] =
                diagnostics[0].nis;
        }

        if (diagnostics[1].valid) {

            values_[InnovationFR][index] =
                diagnostics[1].innovation;

            values_[NISFR][index] =
                diagnostics[1].nis;
        }


        // Advance circular buffer.

        head_ = (head_ + 1) % Capacity;

        if (count_ < Capacity)
            ++count_;

        lastSequence_ = state.sequence;

        lastTimestamp_ = state.timestamp;

        return true;
    }


    void snapshot(Snapshot& output) const
    {
        output.count = count_;

        const std::size_t start =
            (head_ + Capacity - count_) %
            Capacity;

        for (std::size_t i = 0;
             i < count_;
             ++i) {

            const auto source =
                (start + i) % Capacity;

            output.timestamps[i] =
                timestamps_[source];

            for (std::size_t c = 0;
                 c < ChannelCount;
                 ++c) {

                output.values[c][i] =
                    values_[c][source];
            }
        }
    }


    std::size_t size() const noexcept
    {
        return count_;
    }


private:

    static double wrapAngle(double angle)
    {
        return std::atan2(
            std::sin(angle),
            std::cos(angle)
        );
    }


    static double standardDeviation(double variance)
    {
        if (!std::isfinite(variance) ||
            variance < 0.0) {

            return std::numeric_limits<
                double
            >::quiet_NaN();
        }

        return std::sqrt(variance);
    }


    std::array<double, Capacity> timestamps_{};

    std::array<
        std::array<double, Capacity>,
        ChannelCount
    > values_{};

    std::size_t head_ = 0;
    std::size_t count_ = 0;

    std::uint64_t lastSequence_ = 0;

    double lastTimestamp_ = -1.0;

    bool aligned_ = false;

    double initialGTX_ = 0.0;
    double initialGTY_ = 0.0;
    double initialGTYaw_ = 0.0;

    double initialEKFX_ = 0.0;
    double initialEKFY_ = 0.0;
    double initialEKFYaw_ = 0.0;
};

} // namespace estimation
