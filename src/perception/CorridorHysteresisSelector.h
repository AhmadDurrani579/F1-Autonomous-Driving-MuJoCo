#pragma once

#include "TemporalCorridorStabilizer.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

enum class CorridorSource
{
    NONE,
    CARTESIAN,
    CURVED_BASELINE,
    CURVED_TEMPORAL,
    SPLINE
};

struct CorridorCandidate
{
    CorridorSource source =
        CorridorSource::NONE;

    const GroundSurfaceMesh* mesh =
        nullptr;

    double coverage = 0.0;

    bool valid = false;
};

struct CorridorSelectionStatistics
{
    CorridorSource selected =
        CorridorSource::NONE;

    CorridorSource challenger =
        CorridorSource::NONE;

    std::size_t confirmationCount = 0;

    std::size_t totalSwitches = 0;

    double selectedCoverage = 0.0;

    double challengerCoverage = 0.0;

    bool switched = false;

    const char* reason = "EMPTY";
};

class CorridorHysteresisSelector
{
public:

    static constexpr double kSwitchAdvantage =
        2.0;

    static constexpr double kImmediateAdvantage =
        6.0;

    static constexpr std::size_t
        kRequiredConfirmations = 3;

    using Candidates =
        std::array<CorridorCandidate, 4>;

    void reset()
    {
        selected_ = CorridorSource::NONE;

        challenger_ = CorridorSource::NONE;

        confirmations_ = 0;
        totalSwitches_ = 0;

        lastTimestamp_ = -1.0;

        statistics_ =
            CorridorSelectionStatistics{};
    }

    CorridorCandidate select(
        const Candidates& candidates,
        double timestamp)
    {
        statistics_ =
            CorridorSelectionStatistics{};

        if (!std::isfinite(timestamp)) {

            reset();

            return {};
        }

        if (timestamp < lastTimestamp_) {

            reset();
        }

        const bool freshScan =
            timestamp > lastTimestamp_;

        lastTimestamp_ = timestamp;

        const CorridorCandidate* best =
            nullptr;

        const CorridorCandidate* active =
            nullptr;

        for (const auto& candidate :
             candidates) {

            if (!validCandidate(candidate)) {

                continue;
            }

            if (!best ||

                candidate.coverage >
                    best->coverage) {

                best = &candidate;
            }

            if (candidate.source ==
                selected_) {

                active = &candidate;
            }
        }

        if (!best) {

            selected_ =
                CorridorSource::NONE;

            clearChallenger();

            statistics_.reason =
                "NO_VALID_ESTIMATOR";

            statistics_.totalSwitches =
                totalSwitches_;

            return {};
        }

        // Initial selection or immediate
        // fallback when active source fails.

        if (!active) {

            return activate(

                *best,

                selected_ ==
                    CorridorSource::NONE

                    ? "INITIAL_SELECTION"

                    : "ACTIVE_INVALID"
            );
        }

        // Retain current estimator if it
        // remains the strongest candidate.

        if (best->source ==
            selected_) {

            clearChallenger();

            return retain(
                *active,
                "ACTIVE_BEST"
            );
        }

        const double advantage =
            best->coverage -
            active->coverage;

        // A significantly longer corridor
        // should not be delayed by hysteresis.

        if (advantage >=
            kImmediateAdvantage) {

            return activate(

                *best,

                "MAJOR_IMPROVEMENT"
            );
        }

        // Retain the current estimator
        // during small coverage fluctuations.

        if (advantage <
            kSwitchAdvantage) {

            clearChallenger();

            return retain(

                *active,

                "WITHIN_HYSTERESIS"
            );
        }

        // Require the same challenger
        // across consecutive fresh scans.

        if (challenger_ !=
            best->source) {

            challenger_ =
                best->source;

            confirmations_ =
                freshScan ? 1 : 0;

        } else if (freshScan) {

            ++confirmations_;
        }

        if (confirmations_ >=
            kRequiredConfirmations) {

            return activate(

                *best,

                "CONFIRMED_IMPROVEMENT"
            );
        }

        statistics_.challenger =
            challenger_;

        statistics_.challengerCoverage =
            best->coverage;

        statistics_.confirmationCount =
            confirmations_;

        return retain(

            *active,

            "WAITING_CONFIRMATION"
        );
    }

    const CorridorSelectionStatistics&
    statistics() const
    {
        return statistics_;
    }

    static const char* sourceName(
        CorridorSource source)
    {
        switch (source) {

            case CorridorSource::CARTESIAN:

                return "CARTESIAN";

            case CorridorSource::CURVED_BASELINE:

                return "CURVED_BASELINE";

            case CorridorSource::CURVED_TEMPORAL:

                return "CURVED_TEMPORAL";

            case CorridorSource::SPLINE:

                return "SPLINE";

            default:

                return "NONE";
        }
    }

private:

    CorridorSource selected_ =
        CorridorSource::NONE;

    CorridorSource challenger_ =
        CorridorSource::NONE;

    std::size_t confirmations_ = 0;
    std::size_t totalSwitches_ = 0;

    double lastTimestamp_ = -1.0;

    CorridorSelectionStatistics statistics_;

    static bool validCandidate(
        const CorridorCandidate& candidate)
    {
        return

            candidate.valid &&

            candidate.mesh != nullptr &&

            candidate.mesh->statistics.valid &&

            candidate.mesh->vertices.size() >= 4 &&

            candidate.mesh->vertices.size() <= 70 &&

            !candidate.mesh->indices.empty() &&

            std::isfinite(candidate.coverage) &&

            candidate.coverage > 0.0;
    }

    void clearChallenger()
    {
        challenger_ =
            CorridorSource::NONE;

        confirmations_ = 0;
    }

    CorridorCandidate activate(
        const CorridorCandidate& candidate,
        const char* reason)
    {
        const bool changed =
            selected_ != candidate.source;

        if (changed &&

            selected_ !=
                CorridorSource::NONE) {

            ++totalSwitches_;
        }

        selected_ = candidate.source;

        clearChallenger();

        statistics_.selected =
            selected_;

        statistics_.selectedCoverage =
            candidate.coverage;

        statistics_.totalSwitches =
            totalSwitches_;

        statistics_.switched = changed;

        statistics_.reason = reason;

        return candidate;
    }

    CorridorCandidate retain(
        const CorridorCandidate& candidate,
        const char* reason)
    {
        statistics_.selected =
            selected_;

        statistics_.selectedCoverage =
            candidate.coverage;

        statistics_.totalSwitches =
            totalSwitches_;

        statistics_.reason = reason;

        return candidate;
    }
};
