#pragma once

#include "PredictiveCorridorChecker.h"

#include <array>
#include <cmath>
#include <cstddef>

namespace f1 {

class MultiSourceCorridorChecker {

private:

    struct Range {
        std::size_t start = 0;
        std::size_t count = 0;
    };

public:

    static bool fullyContained(
        const PredictiveCorridorResult& result
    ) noexcept {

        return result.valid &&
               result.complete &&
               result.status ==
                   PredictiveCorridorStatus::FullyContained;
    }

private:

    static bool contains(

        const MPCPredictionSnapshot& snapshot,

        const WorldCorridorSnapshot& corridor,

        double now,

        VehicleFootprintDimensions dimensions

    ) noexcept {

        return fullyContained(
            PredictiveCorridorChecker{}.evaluate(
                snapshot,
                corridor,
                now,
                dimensions
            )
        );
    }

public:

    static bool covers(

        const MPCPredictionSnapshot& snapshot,

        const WorldCorridorSnapshot& primary,

        const WorldCorridorSnapshot* alternate,

        double now,

        VehicleFootprintDimensions dimensions = {}

    ) noexcept {

        if (!snapshot.isFresh(now) ||
            snapshot.stateCount < 2 ||
            snapshot.stateCount > snapshot.states.size() ||
            !dimensions.isValid() ||
            !primary.complete ||
            !primary.isFresh(now)) {

            return false;
        }

        // Fast path: one corridor contains the entire path.

        if (contains(
                snapshot, primary, now, dimensions
            )) {

            return true;
        }

        // Require synchronized, complete alternate geometry.

        if (!alternate ||
            !alternate->complete ||
            !alternate->isFresh(now) ||
            alternate->scanSequence != primary.scanSequence ||
            std::abs(
                alternate->timestamp - primary.timestamp
            ) > 1e-9) {

            return false;
        }

        if (contains(
                snapshot, *alternate, now, dimensions
            )) {

            return true;
        }

        // Fixed-capacity iterative subdivision.
        // No recursive function calls.

        constexpr std::size_t capacity =
            MPCPredictionSnapshot::kMaxHorizon + 1;

        std::array<Range, capacity> pending{};

        std::size_t pendingCount = 0;

        pending[pendingCount++] = {
            0, snapshot.stateCount
        };

        // Reuse a single snapshot buffer throughout.

        MPCPredictionSnapshot chunk{};

        chunk.valid = snapshot.valid;
        chunk.timestamp = snapshot.timestamp;
        chunk.sequence = snapshot.sequence;
        chunk.dt = snapshot.dt;

        while (pendingCount > 0) {

            const Range range =
                pending[--pendingCount];

            if (range.count < 2 ||
                range.start >= snapshot.stateCount ||
                range.count >
                    snapshot.stateCount - range.start) {

                return false;
            }

            chunk.stateCount = range.count;

            const double timeOrigin =
                snapshot.states[range.start].time;

            for (std::size_t i = 0;
                 i < range.count;
                 ++i) {

                chunk.states[i] =
                    snapshot.states[range.start + i];

                chunk.states[i].time -= timeOrigin;
            }

            // Evaluate one source at a time.
            // Temporary checker results do not accumulate
            // across subdivision levels.

            if (contains(
                    chunk, primary, now, dimensions
                )) {

                continue;
            }

            if (contains(
                    chunk, *alternate, now, dimensions
                )) {

                continue;
            }

            // An individual swept segment must be fully
            // contained by at least one source.

            if (range.count <= 2) {
                return false;
            }

            if (pendingCount + 2 > pending.size()) {
                return false;
            }

            const std::size_t leftCount =
                range.count / 2 + 1;

            const std::size_t rightStart =
                range.start + leftCount - 1;

            const std::size_t rightCount =
                range.count - leftCount + 1;

            // Push right first, then left.
            // Shared endpoints prevent skipped segments.

            pending[pendingCount++] = {
                rightStart,
                rightCount
            };

            pending[pendingCount++] = {
                range.start,
                leftCount
            };
        }

        return true;
    }
};

} // namespace f1
