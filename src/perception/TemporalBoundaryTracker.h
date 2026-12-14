#pragma once

#include <utility>

#include "RoadCorridorEstimator.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <deque>
#include <limits>
#include <vector>

struct BoundaryTrackingPose
{
    std::array<double, 3> position{};

    std::array<double, 9> rotation{
        1.0, 0.0, 0.0,
        0.0, 1.0, 0.0,
        0.0, 0.0, 1.0
    };

    double timestamp = 0.0;

    bool valid = false;
};

struct TrackedBoundaryEstimate
{
    float y = 0.0f;

    float confidence = 0.0f;

    double age = 0.0;

    std::size_t support = 0;

    bool valid = false;
};

struct BoundaryTrackingStatistics
{
    std::size_t historyFrames = 0;

    std::size_t storedMeasurements = 0;

    std::size_t projectedMeasurements = 0;

    std::size_t historicalLeft = 0;
    std::size_t historicalRight = 0;

    std::size_t recoveredLeft = 0;
    std::size_t recoveredRight = 0;

    std::size_t rejectedAssociations = 0;

    double processingTimeMs = 0.0;

    bool valid = false;
};

class TemporalBoundaryTracker
{
public:

    static constexpr std::size_t
        kMaxHistoryFrames = 5;

    static constexpr double
        kMaxHistoryAge = 0.25;

    static constexpr float
        kAssociationGate = 0.75f;

    static constexpr float
        kWidthTolerance = 0.15f;

    static constexpr int kSections =
        RoadCorridorEstimator::kSections;

    using Estimates = std::array<
        TrackedBoundaryEstimate,
        kSections
    >;

    void reset()
    {
        history_.clear();

        leftEstimates_ = {};
        rightEstimates_ = {};

        statistics_ =
            BoundaryTrackingStatistics{};

        lastTimestamp_ = -1.0;
    }

    bool project(
        const BoundaryTrackingPose& pose)
    {
        statistics_ =
            BoundaryTrackingStatistics{};

        leftEstimates_ = {};
        rightEstimates_ = {};

        if (!validPose(pose)) {

            reset();
            return false;
        }

        if (lastTimestamp_ >= 0.0 &&
            pose.timestamp < lastTimestamp_) {

            reset();
        }

        lastTimestamp_ = pose.timestamp;

        prune(pose.timestamp);

        statistics_.historyFrames =
            history_.size();

        for (auto& bin : leftBins_) {
            bin.clear();
        }

        for (auto& bin : rightBins_) {
            bin.clear();
        }

        // ======================================
        // Transform world measurements into
        // the current LiDAR coordinate frame.
        // ======================================

        for (const auto& frame : history_) {

            const double age =
                pose.timestamp -
                frame.timestamp;

            if (age < 0.0 ||
                age > kMaxHistoryAge) {

                continue;
            }

            const float decay =
                static_cast<float>(
                    std::exp(
                        -age / kMaxHistoryAge
                    )
                );

            for (const auto& point :
                 frame.measurements) {

                const auto local =
                    worldToLocal(
                        point.position,
                        pose
                    );

                if (!std::isfinite(local[0]) ||
                    !std::isfinite(local[1]) ||
                    !std::isfinite(local[2])) {

                    continue;
                }

                if (local[0] <
                        RoadCorridorEstimator::kMinX ||

                    local[0] >=
                        RoadCorridorEstimator::kMaxX ||

                    std::abs(local[1]) >
                        RoadCorridorEstimator::kMaxLateral) {

                    continue;
                }

                // Reject side changes rather
                // than silently reassigning
                // old measurements.

                if ((point.left &&
                     local[1] <= 0.0) ||

                    (!point.left &&
                     local[1] >= 0.0)) {

                    continue;
                }

                const int section =
                    static_cast<int>(
                        (local[0] -
                         RoadCorridorEstimator::kMinX) /
                        RoadCorridorEstimator::kSectionLength
                    );

                if (section < 0 ||
                    section >= kSections) {

                    continue;
                }

                Candidate candidate;

                candidate.y =
                    static_cast<float>(
                        local[1]
                    );

                candidate.weight =
                    point.confidence * decay;

                candidate.age = age;

                if (point.left) {

                    leftBins_[section]
                        .push_back(candidate);

                } else {

                    rightBins_[section]
                        .push_back(candidate);
                }

                ++statistics_
                    .projectedMeasurements;
            }
        }

        // ======================================
        // Estimate historical lateral positions.
        // Reject inconsistent associations.
        // ======================================

        for (int i = 0; i < kSections; ++i) {

            leftEstimates_[i] =
                estimate(leftBins_[i]);

            rightEstimates_[i] =
                estimate(rightBins_[i]);

            if (leftEstimates_[i].valid) {

                ++statistics_.historicalLeft;
            }

            if (rightEstimates_[i].valid) {

                ++statistics_.historicalRight;
            }
        }

        statistics_.valid = true;

        return true;
    }

    // Store only current observed boundaries.
    // Never store recovered historical estimates.

    bool remember(
        const std::vector<RoadBoundarySample>&
            boundaries,

        const GroundStatistics& ground,

        const BoundaryTrackingPose& pose)
    {
        if (!validPose(pose) ||
            !ground.groundDetected ||
            !std::isfinite(ground.planeA) ||
            !std::isfinite(ground.planeB) ||
            !std::isfinite(ground.planeC) ||
            !std::isfinite(ground.planeD) ||
            std::abs(ground.planeC) < 1e-6) {

            return false;
        }

        prune(pose.timestamp);

        if (!history_.empty() &&
            pose.timestamp <=
                history_.back().timestamp) {

            return false;
        }

        HistoryFrame frame;

        frame.timestamp = pose.timestamp;

        frame.measurements.reserve(
            boundaries.size() * 2
        );

        for (const auto& sample : boundaries) {

            // A sufficient original point count
            // distinguishes observed boundaries
            // from ordinary interpolated ones.

            if (sample.leftValid &&
                sample.leftObserved &&
                sample.leftPoints >=
                    RoadCorridorEstimator::
                        kMinBoundaryPoints) {

                appendMeasurement(
                    frame,
                    sample.x,
                    sample.leftY,
                    sample.leftConfidence,
                    true,
                    ground,
                    pose
                );
            }

            if (sample.rightValid &&
                sample.rightObserved &&
                sample.rightPoints >=
                    RoadCorridorEstimator::
                        kMinBoundaryPoints) {

                appendMeasurement(
                    frame,
                    sample.x,
                    sample.rightY,
                    sample.rightConfidence,
                    false,
                    ground,
                    pose
                );
            }
        }

        if (!frame.measurements.empty()) {

            history_.push_back(
                std::move(frame)
            );
        }

        while (history_.size() >
               kMaxHistoryFrames) {

            history_.pop_front();
        }

        statistics_.historyFrames =
            history_.size();

        statistics_.storedMeasurements = 0;

        for (const auto& frame : history_) {

            statistics_.storedMeasurements +=
                frame.measurements.size();
        }

        return true;
    }


    void fuse(
        std::vector<RoadBoundarySample>& samples)
    {
        if (!statistics_.valid) {
            return;
        }

        if (samples.size() != kSections) {
            return;
        }

        for (int i = 0; i < kSections; ++i) {

            auto& sample = samples[i];

            const auto& left = leftEstimates_[i];
            const auto& right = rightEstimates_[i];

            const auto original = sample;

            const auto fuseSide = [&](
                float& y,
                float& confidence,
                bool& valid,
                const TrackedBoundaryEstimate& old,
                std::size_t& recovered)
            {
                if (!old.valid) {
                    return;
                }

                if (valid) {

                    // Do not overwrite conflicting
                    // current measurements.

                    if (std::abs(y - old.y) >
                        kAssociationGate) {

                        ++statistics_
                            .rejectedAssociations;

                        return;
                    }

                    const float currentWeight =
                        std::max(
                            confidence,
                            0.1f
                        );

                    const float historyWeight =
                        old.confidence * 0.5f;

                    y =
                        (y * currentWeight +
                         old.y * historyWeight) /
                        (currentWeight +
                         historyWeight);

                } else if (old.support >= 2 &&
                           old.age <=
                               kMaxHistoryAge &&
                           old.confidence >= 0.15f) {

                    // Recover missing observations
                    // from supported recent history.

                    y = old.y;

                    confidence =
                        old.confidence * 0.65f;

                    valid = true;

                    ++recovered;
                }
            };

            fuseSide(
                sample.leftY,
                sample.leftConfidence,
                sample.leftValid,
                left,
                statistics_.recoveredLeft
            );

            fuseSide(
                sample.rightY,
                sample.rightConfidence,
                sample.rightValid,
                right,
                statistics_.recoveredRight
            );

            if (!sample.valid()) {
                continue;
            }

            const float width =
                sample.leftY - sample.rightY;

            bool validWidth =
                std::isfinite(width) &&
                width >=
                    RoadCorridorEstimator::kMinWidth &&
                width <=
                    RoadCorridorEstimator::kMaxWidth;

            // Compare against historical width
            // only when both sides are supported.

            if (left.valid && right.valid &&
                left.support >= 2 &&
                right.support >= 2) {

                const float oldWidth =
                    left.y - right.y;

                if (oldWidth >=
                    RoadCorridorEstimator::kMinWidth) {

                    const float error =
                        std::abs(width - oldWidth) /
                        oldWidth;

                    if (error > kWidthTolerance) {
                        validWidth = false;
                    }
                }
            }

            if (!validWidth) {

                // Reject the temporal modification.
                // Preserve current scan evidence.

                if (!original.leftValid &&
                    sample.leftValid) {

                    --statistics_.recoveredLeft;
                }

                if (!original.rightValid &&
                    sample.rightValid) {

                    --statistics_.recoveredRight;
                }

                sample = original;

                ++statistics_
                    .rejectedAssociations;
            }
        }
    }

    const Estimates& left() const
    {
        return leftEstimates_;
    }

    const Estimates& right() const
    {
        return rightEstimates_;
    }

    const BoundaryTrackingStatistics&
    statistics() const
    {
        return statistics_;
    }

private:

    struct WorldMeasurement
    {
        std::array<double, 3> position{};

        float confidence = 0.0f;

        bool left = false;
    };

    struct HistoryFrame
    {
        double timestamp = 0.0;

        std::vector<WorldMeasurement>
            measurements;
    };

    struct Candidate
    {
        float y = 0.0f;

        float weight = 0.0f;

        double age = 0.0;
    };

    std::deque<HistoryFrame> history_;

    std::array<
        std::vector<Candidate>,
        kSections
    > leftBins_;

    std::array<
        std::vector<Candidate>,
        kSections
    > rightBins_;

    Estimates leftEstimates_{};
    Estimates rightEstimates_{};

    BoundaryTrackingStatistics statistics_;

    double lastTimestamp_ = -1.0;

    static bool validPose(
        const BoundaryTrackingPose& pose)
    {
        if (!pose.valid ||
            !std::isfinite(pose.timestamp)) {

            return false;
        }

        for (double value : pose.position) {

            if (!std::isfinite(value)) {
                return false;
            }
        }

        for (double value : pose.rotation) {

            if (!std::isfinite(value)) {
                return false;
            }
        }

        return true;
    }

    void prune(double timestamp)
    {
        while (!history_.empty() &&

               timestamp -
                   history_.front().timestamp >
                       kMaxHistoryAge) {

            history_.pop_front();
        }
    }

    static std::array<double, 3> localToWorld(
        const std::array<double, 3>& point,
        const BoundaryTrackingPose& pose)
    {
        const auto& r = pose.rotation;
        const auto& t = pose.position;

        return {

            r[0] * point[0] +
            r[1] * point[1] +
            r[2] * point[2] + t[0],

            r[3] * point[0] +
            r[4] * point[1] +
            r[5] * point[2] + t[1],

            r[6] * point[0] +
            r[7] * point[1] +
            r[8] * point[2] + t[2]
        };
    }

    static std::array<double, 3> worldToLocal(
        const std::array<double, 3>& point,
        const BoundaryTrackingPose& pose)
    {
        const auto& r = pose.rotation;
        const auto& t = pose.position;

        const double x = point[0] - t[0];
        const double y = point[1] - t[1];
        const double z = point[2] - t[2];

        // Inverse rotation: transpose of R.

        return {

            r[0] * x +
            r[3] * y +
            r[6] * z,

            r[1] * x +
            r[4] * y +
            r[7] * z,

            r[2] * x +
            r[5] * y +
            r[8] * z
        };
    }

    static void appendMeasurement(
        HistoryFrame& frame,

        float x,
        float y,
        float confidence,

        bool left,

        const GroundStatistics& ground,

        const BoundaryTrackingPose& pose)
    {
        const double z =
            -(ground.planeA * x +
              ground.planeB * y +
              ground.planeD) /
            ground.planeC;

        if (!std::isfinite(x) ||
            !std::isfinite(y) ||
            !std::isfinite(z) ||
            !std::isfinite(confidence) ||
            confidence <= 0.0f) {

            return;
        }

        WorldMeasurement measurement;

        measurement.position =
            localToWorld(
                {x, y, z},
                pose
            );

        measurement.confidence =
            std::clamp(
                confidence,
                0.0f,
                1.0f
            );

        measurement.left = left;

        frame.measurements.push_back(
            measurement
        );
    }

    TrackedBoundaryEstimate estimate(
        const std::vector<Candidate>& candidates)
    {
        TrackedBoundaryEstimate result;

        if (candidates.empty()) {
            return result;
        }

        // Use the strongest recent observation
        // as the initial association reference.

        const auto best =
            std::max_element(
                candidates.begin(),
                candidates.end(),

                [](const Candidate& a,
                   const Candidate& b) {

                    return a.weight <
                           b.weight;
                }
            );

        const float reference = best->y;

        double weightedPosition = 0.0;
        double totalWeight = 0.0;

        double newestAge =
            std::numeric_limits<double>::max();

        for (const auto& candidate :
             candidates) {

            if (std::abs(
                    candidate.y - reference
                ) > kAssociationGate) {

                ++statistics_
                    .rejectedAssociations;

                continue;
            }

            weightedPosition +=
                candidate.y *
                candidate.weight;

            totalWeight += candidate.weight;

            newestAge = std::min(
                newestAge,
                candidate.age
            );

            ++result.support;
        }

        if (totalWeight <= 1e-6) {
            return result;
        }

        result.y =
            static_cast<float>(
                weightedPosition /
                totalWeight
            );

        // Historical estimates deliberately
        // receive lower confidence than
        // strong current observations.

        result.confidence =
            std::min(
                0.65f,

                static_cast<float>(
                    totalWeight /
                    result.support
                )
            );

        result.age = newestAge;

        result.valid =
            std::isfinite(result.y) &&
            result.confidence > 0.05f;

        return result;
    }
};
