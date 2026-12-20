#pragma once

#include "CorridorContainmentChecker.h"
#include "MPCFootprintPrediction.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace f1 {

enum class PredictiveCorridorStatus {

    Unknown,
    FullyContained,
    PartialCoverage,
    NoCoverage
};

struct PredictiveCorridorResult {

    static constexpr std::size_t kInvalidIndex =
        std::numeric_limits<std::size_t>::max();

    PredictiveCorridorStatus status =
        PredictiveCorridorStatus::Unknown;

    CorridorTopologyResult topology{};

    std::array<
        CorridorContainmentResult,
        MPCFootprintPrediction::kMaxStates
    > footprints{};

    std::array<
        CorridorContainmentResult,
        MPCFootprintPrediction::kMaxSegments
    > segments{};

    std::size_t footprintCount = 0;
    std::size_t segmentCount = 0;

    std::size_t containedFootprints = 0;
    std::size_t partialFootprints = 0;
    std::size_t uncoveredFootprints = 0;

    std::size_t containedSegments = 0;
    std::size_t partialSegments = 0;
    std::size_t uncoveredSegments = 0;

    std::size_t topologyValidations = 0;
    std::size_t triangleChecks = 0;
    std::size_t exactClippingChecks = 0;

    std::uint64_t predictionSequence = 0;
    std::uint64_t corridorScanSequence = 0;

    double predictionTimestamp = 0.0;
    double corridorTimestamp = 0.0;

    double assessmentTimestamp = 0.0;

    double initialCoverageRatio = 0.0;
    double minimumCoverageRatio = 1.0;

    double minimumConfidence = 1.0;

    std::size_t minimumCoverageSegment =
        kInvalidIndex;

    std::size_t firstIncompleteSegment =
        kInvalidIndex;

    double firstIncompleteStartTime =
        std::numeric_limits<double>::infinity();

    double firstIncompleteEndTime =
        std::numeric_limits<double>::infinity();

    bool initialIncomplete = false;

    bool anyCoveredArea = false;

    double processingMs = 0.0;

    bool valid = false;
    bool complete = false;
};

class PredictiveCorridorChecker {

private:

    static void accumulate(

        const CorridorContainmentResult& measurement,

        PredictiveCorridorResult& result

    ) noexcept {

        result.triangleChecks +=
            measurement.triangleChecks;

        result.exactClippingChecks +=
            measurement.exactChecks;

        result.minimumCoverageRatio =
            std::min(

                result.minimumCoverageRatio,

                measurement.coverageRatio
            );

        if (measurement.contributingTriangles > 0) {

            result.minimumConfidence =
                std::min(

                    result.minimumConfidence,

                    measurement.minimumConfidence
                );

            result.anyCoveredArea = true;
        }
    }

    static void recordIncomplete(

        double startTime,

        double endTime,

        std::size_t segmentIndex,

        PredictiveCorridorResult& result

    ) noexcept {

        if (

            startTime <
                result.firstIncompleteStartTime ||

            (

                startTime ==
                    result.firstIncompleteStartTime &&

                endTime <
                    result.firstIncompleteEndTime
            )

        ) {

            result.firstIncompleteStartTime =
                startTime;

            result.firstIncompleteEndTime =
                endTime;

            result.firstIncompleteSegment =
                segmentIndex;
        }
    }

public:

    PredictiveCorridorResult evaluate(

        const MPCPredictionSnapshot& snapshot,

        const WorldCorridorSnapshot& corridor,

        double simulationTime,

        VehicleFootprintDimensions dimensions = {}

    ) const noexcept {

        PredictiveCorridorResult result{};

        result.assessmentTimestamp =
            simulationTime;

        result.predictionSequence =
            snapshot.sequence;

        result.corridorScanSequence =
            corridor.scanSequence;

        result.predictionTimestamp =
            snapshot.timestamp;

        result.corridorTimestamp =
            corridor.timestamp;

        const auto start =
            std::chrono::steady_clock::now();

        auto finish = [&]() noexcept {

            result.processingMs =
                std::chrono::duration<double, std::milli>(

                    std::chrono::steady_clock::now() -
                    start

                ).count();

            return result;
        };

        // ==========================================
        // Validate prediction and corridor freshness.
        // ==========================================

        if (

            !snapshot.isFresh(simulationTime) ||

            !corridor.isFresh(simulationTime) ||

            !corridor.complete ||

            !dimensions.isValid() ||

            snapshot.stateCount < 2 ||

            snapshot.stateCount >
                snapshot.states.size() ||

            !std::isfinite(snapshot.states[0].time) ||

            std::abs(snapshot.states[0].time) > 1e-9

        ) {

            return finish();
        }

        MPCFootprintPrediction occupancy;

        if (!occupancy.build(

                snapshot,

                simulationTime,

                dimensions

            )) {

            return finish();
        }

        CorridorContainmentChecker checker;

        // ==========================================
        // Validate topology ONCE per assessment.
        // ==========================================

        ++result.topologyValidations;

        result.topology =
            checker.validateTopology(

                corridor,

                simulationTime
            );

        if (!result.topology.valid) {

            return finish();
        }

        result.footprintCount =
            occupancy.footprintCount;

        result.segmentCount =
            occupancy.segmentCount;

        // ==========================================
        // Evaluate every discrete footprint.
        // ==========================================

        for (std::size_t i = 0;
             i < occupancy.footprintCount;
             ++i) {

            const auto& footprint =
                occupancy.footprints[i];

            auto& measurement =
                result.footprints[i];

            measurement = checker.evaluateValidated(

                footprint.corners,

                footprint.corners.size(),

                corridor,

                simulationTime
            );

            if (!measurement.valid) {

                return finish();
            }

            accumulate(measurement, result);

            if (i == 0) {

                result.initialCoverageRatio =
                    measurement.coverageRatio;

                result.initialIncomplete =

                    measurement.status !=
                        CorridorContainmentStatus::Contained;
            }

            switch (measurement.status) {

                case CorridorContainmentStatus::Contained:

                    ++result.containedFootprints;

                    break;

                case CorridorContainmentStatus::PartiallyCovered:

                    ++result.partialFootprints;

                    break;

                case CorridorContainmentStatus::Uncovered:

                    ++result.uncoveredFootprints;

                    break;

                default:

                    return finish();
            }

            if (measurement.status !=
                CorridorContainmentStatus::Contained) {

                recordIncomplete(

                    footprint.time,

                    footprint.time,

                    PredictiveCorridorResult::kInvalidIndex,

                    result
                );
            }
        }

        // ==========================================
        // Evaluate continuous swept occupancy.
        // ==========================================

        double minimumSweptCoverage =
            std::numeric_limits<double>::infinity();

        for (std::size_t i = 0;
             i < occupancy.segmentCount;
             ++i) {

            const auto& segment =
                occupancy.segments[i];

            auto& measurement =
                result.segments[i];

            measurement = checker.evaluateValidated(

                segment.vertices,

                segment.vertexCount,

                corridor,

                simulationTime
            );

            if (!measurement.valid) {

                return finish();
            }

            accumulate(measurement, result);

            if (measurement.coverageRatio <
                minimumSweptCoverage) {

                minimumSweptCoverage =
                    measurement.coverageRatio;

                result.minimumCoverageSegment = i;
            }

            switch (measurement.status) {

                case CorridorContainmentStatus::Contained:

                    ++result.containedSegments;

                    break;

                case CorridorContainmentStatus::PartiallyCovered:

                    ++result.partialSegments;

                    break;

                case CorridorContainmentStatus::Uncovered:

                    ++result.uncoveredSegments;

                    break;

                default:

                    return finish();
            }

            if (measurement.status !=
                CorridorContainmentStatus::Contained) {

                recordIncomplete(

                    segment.startTime,

                    segment.endTime,

                    i,

                    result
                );
            }
        }

        // ==========================================
        // Final coverage classification.
        // ==========================================

        result.valid = true;

        // Complete computational assessment,
        // not necessarily complete road coverage.

        result.complete = true;

        if (

            result.containedFootprints ==
                result.footprintCount &&

            result.containedSegments ==
                result.segmentCount

        ) {

            result.status =
                PredictiveCorridorStatus::FullyContained;

        } else if (

            result.uncoveredFootprints ==
                result.footprintCount &&

            result.uncoveredSegments ==
                result.segmentCount

        ) {

            result.status =
                PredictiveCorridorStatus::NoCoverage;

        } else {

            result.status =
                PredictiveCorridorStatus::PartialCoverage;
        }

        if (!result.anyCoveredArea) {

            result.minimumConfidence = 0.0;
        }

        return finish();
    }
};

}  // namespace f1
