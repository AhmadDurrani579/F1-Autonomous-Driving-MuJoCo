#pragma once

#include <array>
#include <cstddef>
#include <cmath>
#include <limits>

#include "SensorTypes.h"
#include "WheelEncoderDiagnostics.h"

class WheelEncoderHistoryBuffer {
public:

    static constexpr std::size_t Capacity = 1000;

    static constexpr double HistorySeconds = 10.0;

    static constexpr std::size_t WheelCount = 4;

    // Each group contains four channels:
    // FL, FR, RL, RR.

    enum Channel {

        AngularVelocity = 0,

        WheelSpeed = 4,

        ReferenceVelocity = 8,

        VelocityError = 12,

        SlipPercent = 16,

        ChannelCount = 20
    };

    struct Snapshot {

        std::array<double, Capacity> timestamps{};

        std::array<
            std::array<double, Capacity>,
            ChannelCount
        > channels{};

        std::size_t count = 0;
    };


    void clear()
    {
        next_ = 0;

        count_ = 0;

        lastTimestamp_ = -1.0;
    }


    void push(
        const WheelEncoderData& encoder,
        const WheelEncoderDiagnosticsData& diagnostics)
    {
        if (!encoder.valid ||
            !std::isfinite(encoder.timestamp)) {

            return;
        }

        // Reject diagnostics from another sample.

        const bool synchronized =
            std::isfinite(diagnostics.timestamp) &&
            encoder.sequence == diagnostics.sequence &&
            std::abs(
                encoder.timestamp -
                diagnostics.timestamp
            ) < 1e-9;

        // Detect a new session or simulation rewind.

        if (encoder.sequence == 1 ||
            encoder.timestamp < lastTimestamp_) {

            clear();
        }

        // Prevent duplicate timestamps.

        if (count_ > 0 &&
            encoder.timestamp <= lastTimestamp_) {

            return;
        }

        const double nan =
            std::numeric_limits<double>::quiet_NaN();

        timestamps_[next_] =
            encoder.timestamp;

        for (std::size_t i = 0;
             i < WheelCount;
             ++i) {

            const auto& wheel =
                encoder.wheels[i];

            const auto& diagnostic =
                diagnostics.wheels[i];

            const bool wheelValid =
                wheel.valid;

            const bool referenceValid =
                synchronized &&
                wheelValid &&
                diagnostic.referenceValid;

            const bool slipValid =
                synchronized &&
                wheelValid &&
                diagnostic.slipValid;

            // Raw angular velocity.

            channels_[AngularVelocity + i][next_] =
                wheelValid
                    ? wheel.angularVelocity
                    : nan;

            // Nominal circumferential velocity.

            channels_[WheelSpeed + i][next_] =
                wheelValid
                    ? wheel.linearVelocity
                    : nan;

            // Expected rolling-direction velocity.

            channels_[ReferenceVelocity + i][next_] =
                referenceValid
                    ? diagnostic.referenceVelocity
                    : nan;

            // Measured minus reference velocity.

            channels_[VelocityError + i][next_] =
                referenceValid
                    ? diagnostic.velocityError
                    : nan;

            // Convert dimensionless slip ratio
            // into percentage for visualization.

            channels_[SlipPercent + i][next_] =
                slipValid
                    ? diagnostic.slipRatio * 100.0
                    : nan;
        }

        // Advance the circular write position.

        next_ = (next_ + 1) % Capacity;

        if (count_ < Capacity) {

            ++count_;
        }

        lastTimestamp_ = encoder.timestamp;
    }


    std::size_t size() const
    {
        return count_;
    }


    double latestTimestamp() const
    {
        return lastTimestamp_;
    }


    void snapshot(Snapshot& output) const
    {
        output.count = count_;

        const std::size_t oldest =
            (next_ + Capacity - count_) % Capacity;

        // Copy samples in chronological order.

        for (std::size_t i = 0;
             i < count_;
             ++i) {

            const std::size_t index =
                (oldest + i) % Capacity;

            output.timestamps[i] =
                timestamps_[index];

            for (std::size_t c = 0;
                 c < ChannelCount;
                 ++c) {

                output.channels[c][i] =
                    channels_[c][index];
            }
        }
    }


private:

    std::array<double, Capacity> timestamps_{};

    std::array<
        std::array<double, Capacity>,
        ChannelCount
    > channels_{};

    std::size_t next_ = 0;

    std::size_t count_ = 0;

    double lastTimestamp_ = -1.0;
};
