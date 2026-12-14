#pragma once

#include "TemporalBoundaryTracker.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <deque>
#include <vector>
#include <utility>

struct CurvedBoundaryObservation
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    float confidence = 0.0f;

    bool left = false;
};

struct ProjectedCurvedBoundary
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    double age = 0.0;

    float confidence = 0.0f;

    bool left = false;

    std::size_t frameId = 0;
};

struct CurvedHistoryStatistics
{
    std::size_t frames = 0;
    std::size_t stored = 0;
    std::size_t projected = 0;

    bool valid = false;
};

class CurvedBoundaryHistory
{
public:

    static constexpr std::size_t kMaxFrames = 5;

    static constexpr double kMaxAge = 0.25;

    static constexpr double kDecayTime = 0.20;

    static constexpr float kMaxConfidence = 0.65f;

    void reset()
    {
        frames_.clear();
        projected_.clear();

        statistics_ = CurvedHistoryStatistics{};

        lastTimestamp_ = -1.0;
        nextFrameId_ = 0;
    }

    bool project(const BoundaryTrackingPose& pose)
    {
        projected_.clear();

        statistics_ = CurvedHistoryStatistics{};

        if (!validPose(pose)) {

            reset();

            return false;
        }

        if (pose.timestamp < lastTimestamp_) {

            reset();
        }

        prune(pose.timestamp);

        lastTimestamp_ = pose.timestamp;

        for (const auto& frame : frames_) {

            const double age =
                pose.timestamp - frame.timestamp;

            if (age <= 0.0 ||
                age > kMaxAge) {

                continue;
            }

            const double decay =
                std::exp(-age / kDecayTime);

            for (const auto& point :
                 frame.observations) {

                const double dx =
                    point.x - pose.position[0];

                const double dy =
                    point.y - pose.position[1];

                const double dz =
                    point.z - pose.position[2];

                const auto& r = pose.rotation;

                ProjectedCurvedBoundary local;

                // World -> current LiDAR frame.
                // Inverse rotation = transpose.

                local.x =
                    r[0] * dx +
                    r[3] * dy +
                    r[6] * dz;

                local.y =
                    r[1] * dx +
                    r[4] * dy +
                    r[7] * dz;

                local.z =
                    r[2] * dx +
                    r[5] * dy +
                    r[8] * dz;

                local.age = age;

                local.left = point.left;

                local.frameId = frame.id;

                local.confidence =
                    std::min(
                        kMaxConfidence,
                        static_cast<float>(
                            point.confidence * decay
                        )
                    );

                if (!std::isfinite(local.x) ||
                    !std::isfinite(local.y) ||
                    !std::isfinite(local.z) ||
                    local.confidence < 0.10f) {

                    continue;
                }

                if (std::hypot(
                        local.x,
                        local.y
                    ) > 80.0) {

                    continue;
                }

                projected_.push_back(local);
            }
        }

        statistics_.projected =
            projected_.size();

        statistics_.valid = true;

        updateStatistics();

        return true;
    }

    void remember(
        const std::vector<CurvedBoundaryObservation>&
            observations,

        const BoundaryTrackingPose& pose)
    {
        if (!validPose(pose) ||
            observations.empty()) {

            return;
        }

        if (pose.timestamp < lastTimestamp_) {

            reset();
        }

        prune(pose.timestamp);

        if (!frames_.empty() &&
            frames_.back().timestamp ==
                pose.timestamp) {

            return;
        }

        Frame frame;

        frame.timestamp = pose.timestamp;
        frame.id = nextFrameId_++;

        frame.observations.reserve(
            observations.size()
        );

        const auto& r = pose.rotation;

        for (const auto& point : observations) {

            if (!std::isfinite(point.x) ||
                !std::isfinite(point.y) ||
                !std::isfinite(point.z) ||
                !std::isfinite(point.confidence) ||
                point.confidence < 0.20f) {

                continue;
            }

            CurvedBoundaryObservation world;

            // Current LiDAR frame -> world.

            world.x =
                pose.position[0] +
                r[0] * point.x +
                r[1] * point.y +
                r[2] * point.z;

            world.y =
                pose.position[1] +
                r[3] * point.x +
                r[4] * point.y +
                r[5] * point.z;

            world.z =
                pose.position[2] +
                r[6] * point.x +
                r[7] * point.y +
                r[8] * point.z;

            world.left = point.left;

            world.confidence =
                std::clamp(
                    point.confidence,
                    0.0f,
                    1.0f
                );

            frame.observations.push_back(world);
        }

        if (frame.observations.empty()) {

            return;
        }

        frames_.push_back(std::move(frame));

        while (frames_.size() > kMaxFrames) {

            frames_.pop_front();
        }

        lastTimestamp_ = pose.timestamp;

        updateStatistics();
    }

    const std::vector<ProjectedCurvedBoundary>&
    projected() const
    {
        return projected_;
    }

    const CurvedHistoryStatistics&
    statistics() const
    {
        return statistics_;
    }

private:

    struct Frame
    {
        double timestamp = 0.0;

        std::size_t id = 0;

        std::vector<CurvedBoundaryObservation>
            observations;
    };

    std::deque<Frame> frames_;

    std::vector<ProjectedCurvedBoundary>
        projected_;

    CurvedHistoryStatistics statistics_;

    double lastTimestamp_ = -1.0;

    std::size_t nextFrameId_ = 0;

    void prune(double timestamp)
    {
        while (!frames_.empty() &&

               timestamp -
                   frames_.front().timestamp >
                   kMaxAge) {

            frames_.pop_front();
        }
    }

    void updateStatistics()
    {
        statistics_.frames = frames_.size();

        statistics_.stored = 0;

        for (const auto& frame : frames_) {

            statistics_.stored +=
                frame.observations.size();
        }
    }

    static bool validPose(
        const BoundaryTrackingPose& pose)
    {
        if (!pose.valid ||
            !std::isfinite(pose.timestamp)) {

            return false;
        }

        for (const auto value : pose.position) {

            if (!std::isfinite(value)) {

                return false;
            }
        }

        for (const auto value : pose.rotation) {

            if (!std::isfinite(value)) {

                return false;
            }
        }

        return true;
    }
};
