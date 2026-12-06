#pragma once

#include <array>
#include <cstddef>
#include <cmath>
#include <limits>

#include "SensorTypes.h"

class IMUHistoryBuffer {
public:
    static constexpr std::size_t Capacity = 2500;

    static constexpr double HistorySeconds = 10.0;

    enum Channel {
        Ax = 0,
        Ay,
        Az,
        Gx,
        Gy,
        Gz,
        GroundTruthWz,
        FLNormal,
        FRNormal,
        RLNormal,
        RRNormal,
        ChannelCount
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
        const IMUData& imu,
        const GroundTruthData& gt)
    {
        if (!imu.valid ||
            !std::isfinite(imu.timestamp)) {
            return;
        }

        if (imu.sequence == 1 ||
            imu.timestamp < lastTimestamp_) {
            clear();
        }

        if (count_ > 0 &&
            imu.timestamp <= lastTimestamp_) {
            return;
        }

        const double nan =
            std::numeric_limits<double>::quiet_NaN();

        const bool synchronized =
            std::abs(
                imu.timestamp - gt.timestamp
            ) < 1e-9;

        timestamps_[next_] = imu.timestamp;

        channels_[Ax][next_] =
            imu.linearAcceleration.x;

        channels_[Ay][next_] =
            imu.linearAcceleration.y;

        channels_[Az][next_] =
            imu.linearAcceleration.z;

        channels_[Gx][next_] =
            imu.angularVelocity.x;

        channels_[Gy][next_] =
            imu.angularVelocity.y;

        channels_[Gz][next_] =
            imu.angularVelocity.z;

        channels_[GroundTruthWz][next_] =
            synchronized && gt.stateValid
                ? gt.angularVelocity.z
                : nan;

        for (std::size_t w = 0; w < 4; ++w) {

            channels_[FLNormal + w][next_] =
                synchronized && gt.contactsValid
                    ? gt.wheels[w].normalForce
                    : nan;
        }

        next_ = (next_ + 1) % Capacity;

        if (count_ < Capacity) {
            ++count_;
        }

        lastTimestamp_ = imu.timestamp;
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

        for (std::size_t i = 0; i < count_; ++i) {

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
