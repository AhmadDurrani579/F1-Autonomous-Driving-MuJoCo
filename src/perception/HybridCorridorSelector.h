#pragma once

#include "CorridorMapExtractor.h"
#include "CorridorCoverage.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

enum class HybridCorridorSource
{
    NONE,
    STABILIZED,
    PERSISTENT_MAP
};

struct HybridCorridorStatistics
{
    HybridCorridorSource selected =
        HybridCorridorSource::NONE;

    double stableCoverage = 0.0;
    double mapCoverage = 0.0;
    double selectedCoverage = 0.0;

    double coverageRatio = 0.0;
    double mapConfidence = 0.0;

    double mapOldestAge = 0.0;

    std::size_t confirmationCount = 0;
    std::size_t totalSwitches = 0;

    bool stableValid = false;
    bool mapValid = false;
    bool outputValid = false;

    bool switched = false;
    bool fallback = false;

    const char* reason = "EMPTY";
};

class HybridCorridorSelector
{
public:

    static constexpr double kEntryRatio = 0.90;

    static constexpr double kExitRatio = 0.75;

    static constexpr double kMinConfidence = 0.30;

    static constexpr double kMaxAge = 0.35;

    static constexpr std::size_t
        kConfirmationScans = 3;

    void reset()
    {
        active_ =
            HybridCorridorSource::NONE;

        confirmationCount_ = 0;

        totalSwitches_ = 0;

        lastTimestamp_ = -1.0;

        stats_ =
            HybridCorridorStatistics{};
    }

    const HybridCorridorStatistics&
    statistics() const
    {
        return stats_;
    }

    static const char* sourceName(
        HybridCorridorSource source)
    {
        switch (source) {

            case HybridCorridorSource::STABILIZED:
                return "STABILIZED";

            case HybridCorridorSource::PERSISTENT_MAP:
                return "PERSISTENT_MAP";

            default:
                return "NONE";
        }
    }

    bool select(

        const GroundSurfaceMesh& stable,

        const CorridorMapExtractionResult& map,

        double timestamp,

        GroundSurfaceMesh& output)
    {
        output = GroundSurfaceMesh{};

        stats_ = HybridCorridorStatistics{};

        if (!std::isfinite(timestamp)) {

            reset();

            stats_.reason =
                "INVALID_TIMESTAMP";

            return false;
        }

        if (timestamp < lastTimestamp_) {

            reset();
        }

        const bool newScan =
            timestamp > lastTimestamp_;

        lastTimestamp_ = timestamp;

        // ==================================
        // 1. Calculate comparable coverage
        // ==================================

        stats_.stableCoverage =
            CorridorCoverage::forward(stable);

        stats_.mapCoverage =
            CorridorCoverage::forward(map.mesh);

        stats_.mapConfidence =
            map.statistics.meanConfidence;

        stats_.mapOldestAge =
            map.statistics.oldestAge;

        stats_.stableValid =

            stable.statistics.valid &&

            stats_.stableCoverage > 0.0;

        stats_.mapValid =

            map.statistics.valid &&

            map.mesh.statistics.valid &&

            stats_.mapCoverage > 0.0 &&

            std::isfinite(
                stats_.mapConfidence
            ) &&

            std::isfinite(
                stats_.mapOldestAge
            ) &&

            stats_.mapConfidence >=
                kMinConfidence &&

            stats_.mapOldestAge >= 0.0 &&

            stats_.mapOldestAge <= kMaxAge;

        if (stats_.stableValid) {

            stats_.coverageRatio =

                stats_.mapCoverage /

                stats_.stableCoverage;
        }

        HybridCorridorSource chosen =
            active_;

        // ==================================
        // 2. Mandatory validity decisions
        // ==================================

        if (!stats_.stableValid &&
            !stats_.mapValid) {

            chosen =
                HybridCorridorSource::NONE;

            confirmationCount_ = 0;

            stats_.reason =
                "BOTH_INVALID";

        } else if (!stats_.mapValid) {

            chosen =
                HybridCorridorSource::STABILIZED;

            confirmationCount_ = 0;

            stats_.fallback = true;

            stats_.reason =
                "MAP_INVALID_OR_LOW_QUALITY";

        } else if (!stats_.stableValid) {

            chosen =
                HybridCorridorSource::PERSISTENT_MAP;

            confirmationCount_ = 0;

            stats_.reason =
                "STABLE_INVALID";

        } else {

            // ==============================
            // 3. Hysteresis while map active
            // ==============================

            if (active_ ==
                HybridCorridorSource::PERSISTENT_MAP) {

                confirmationCount_ = 0;

                if (stats_.coverageRatio <
                    kExitRatio) {

                    chosen =
                        HybridCorridorSource::STABILIZED;

                    stats_.fallback = true;

                    stats_.reason =
                        "MAP_COVERAGE_LOSS";

                } else {

                    chosen =
                        HybridCorridorSource::PERSISTENT_MAP;

                    stats_.reason =
                        "MAP_RETAINED";
                }

            } else {

                // ==========================
                // 4. Confirm map eligibility
                // across multiple fresh scans
                // ==========================

                chosen =
                    HybridCorridorSource::STABILIZED;

                if (stats_.coverageRatio >=
                    kEntryRatio) {

                    if (newScan) {

                        ++confirmationCount_;
                    }

                    if (confirmationCount_ >=
                        kConfirmationScans) {

                        chosen =
                            HybridCorridorSource::PERSISTENT_MAP;

                        confirmationCount_ = 0;

                        stats_.reason =
                            "MAP_CONFIRMED";

                    } else {

                        stats_.reason =
                            "MAP_CONFIRMATION_PENDING";
                    }

                } else {

                    confirmationCount_ = 0;

                    stats_.reason =
                        "STABLE_PREFERRED";
                }
            }
        }

        // ==================================
        // 5. Track source transitions
        // ==================================

        if (chosen != active_) {

            stats_.switched = true;

            if (active_ !=
                HybridCorridorSource::NONE) {

                ++totalSwitches_;
            }

            active_ = chosen;
        }

        // ==================================
        // 6. Export selected geometry
        // ==================================

        switch (chosen) {

            case HybridCorridorSource::STABILIZED:

                output = stable;

                stats_.selectedCoverage =
                    stats_.stableCoverage;

                break;

            case HybridCorridorSource::PERSISTENT_MAP:

                output = map.mesh;

                stats_.selectedCoverage =
                    stats_.mapCoverage;

                break;

            default:

                output =
                    GroundSurfaceMesh{};

                break;
        }

        stats_.selected =
            chosen;

        stats_.confirmationCount =
            confirmationCount_;

        stats_.totalSwitches =
            totalSwitches_;

        stats_.outputValid =

            output.statistics.valid &&

            stats_.selectedCoverage > 0.0;

        return stats_.outputValid;
    }

private:

    HybridCorridorSource active_ =
        HybridCorridorSource::NONE;

    std::size_t confirmationCount_ = 0;

    std::size_t totalSwitches_ = 0;

    double lastTimestamp_ = -1.0;

    HybridCorridorStatistics stats_;
};
