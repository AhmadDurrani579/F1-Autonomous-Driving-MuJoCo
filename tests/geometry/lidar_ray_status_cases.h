#pragma once

#include "sensors/LiDARRayStatus.h"
#include "sensors/SensorTypes.h"

#include <cstdio>
#include <limits>
#include <utility>

inline bool runLiDARRayStatusCases()
{
    bool passed = true;

    auto check = [&](bool condition, const char* name) {

        std::printf(
            "%s: %s\n",
            condition ? "PASS" : "FAIL",
            name
        );

        passed = passed && condition;
    };

    auto classify = [](double distance, int geom) {

        return LiDARRayClassifier::classify(

            distance,

            geom,

            4013,

            0.5,

            200.0
        );
    };

    check(

        classify(10.0, 100) ==
            LiDARRayStatus::ValidHit,

        "Valid geometric return"
    );

    check(

        classify(-1.0, -1) ==
            LiDARRayStatus::NoHit,

        "No-hit sentinel classification"
    );

    check(

        classify(0.25, 100) ==
            LiDARRayStatus::BelowMinimumRange,

        "Minimum-range obstruction preservation"
    );

    check(

        classify(0.0, 100) ==
            LiDARRayStatus::BelowMinimumRange,

        "Zero-distance obstruction"
    );

    check(

        classify(0.5, 100) ==
            LiDARRayStatus::ValidHit,

        "Minimum range boundary"
    );

    check(

        classify(200.0, 100) ==
            LiDARRayStatus::ValidHit,

        "Maximum range boundary"
    );

    check(

        classify(200.1, 100) ==
            LiDARRayStatus::Invalid,

        "Beyond-range rejection"
    );

    check(

        classify(-1.0, 100) ==
            LiDARRayStatus::Invalid,

        "Inconsistent no-hit geometry"
    );

    check(

        classify(10.0, -1) ==
            LiDARRayStatus::Invalid,

        "Missing geometry rejection"
    );

    check(

        classify(10.0, 4013) ==
            LiDARRayStatus::Invalid,

        "Geometry index overflow rejection"
    );

    check(

        classify(-2.0, -1) ==
            LiDARRayStatus::Invalid,

        "Invalid negative distance rejection"
    );

    check(

        classify(
            std::numeric_limits<double>::quiet_NaN(),
            -1
        ) == LiDARRayStatus::Invalid,

        "NaN measurement rejection"
    );

    check(

        classify(
            std::numeric_limits<double>::infinity(),
            -1
        ) == LiDARRayStatus::Invalid,

        "Infinite measurement rejection"
    );

    check(

        LiDARRayClassifier::classify(

            10.0, 100, 4013, 10.0, 5.0

        ) == LiDARRayStatus::Invalid,

        "Invalid range configuration rejection"
    );

    // Verify that the existing measurement type
    // transports the additional organized evidence.

    LiDARData source{};

    source.valid = true;

    source.timestamp = 10.0;

    source.sequence = 42;

    source.totalRays = 16384;

    source.verticalChannels = 64;

    source.horizontalSamples = 256;

    source.ranges.assign(
        source.totalRays,
        -1.0f
    );

    source.rayStatuses.assign(

        source.totalRays,

        LiDARRayStatus::NoHit
    );

    source.rayMinimumRangeM = 0.5;

    source.rayMaximumRangeM = 200.0;

    source.ranges[100] = 15.0f;

    source.rayStatuses[100] =
        LiDARRayStatus::ValidHit;

    source.rayStatuses[101] =
        LiDARRayStatus::BelowMinimumRange;

    LiDARData copy = source;

    check(

        copy.rayStatuses.size() == 16384 &&

        copy.rayStatuses[100] ==
            LiDARRayStatus::ValidHit &&

        copy.rayStatuses[101] ==
            LiDARRayStatus::BelowMinimumRange,

        "Organized measurement copy"
    );

    LiDARData destination = std::move(source);

    check(

        destination.rayStatuses.size() == 16384 &&

        destination.ranges.size() == 16384 &&

        destination.rayStatuses[100] ==
            LiDARRayStatus::ValidHit &&

        destination.ranges[100] == 15.0f &&

        destination.rayStatuses[101] ==
            LiDARRayStatus::BelowMinimumRange &&

        destination.ranges[101] == -1.0f,

        "Asynchronous measurement move compatibility"
    );

    check(

        destination.timestamp == 10.0 &&

        destination.sequence == 42 &&

        destination.rayMinimumRangeM == 0.5 &&

        destination.rayMaximumRangeM == 200.0,

        "Measurement metadata preservation"
    );

    check(

        sizeof(LiDARRayStatus) == 1,

        "One-byte ray status representation"
    );

    std::printf(

        "Organized ray status storage: %zu bytes\n",

        destination.rayStatuses.size() *
            sizeof(LiDARRayStatus)
    );

    destination = LiDARData{};

    check(

        destination.rayStatuses.empty() &&

        destination.ranges.empty() &&

        destination.rayMinimumRangeM == 0.0 &&

        destination.rayMaximumRangeM == 0.0 &&

        !destination.valid,

        "Measurement reset clears ray evidence"
    );

    std::printf(

        "\nPHASE 64.3.4.2 RAY STATUS VALIDATION %s\n",

        passed ? "PASSED" : "FAILED"
    );

    return passed;
}
