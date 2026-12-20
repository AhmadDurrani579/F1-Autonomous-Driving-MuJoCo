#pragma once

#include "geometry/HazardPersistence.h"

#include <cstdio>

inline bool runHazardPersistenceCases()
{
    using namespace f1;
    using Status = PersistentHazardStatus;

    HazardPersistence persistence;

    TemporalHazardResult clear{};
    TemporalHazardResult collision{};
    TemporalHazardResult unknown{};
    TemporalHazardResult elapsed{};
    TemporalHazardResult lowClearance{};

    clear.status =
        TemporalHazardStatus::NoDetectedOverlap;

    clear.fresh = true;
    clear.complete = true;

    collision.status =
        TemporalHazardStatus::FutureCollision;

    collision.fresh = true;
    collision.complete = true;
    collision.candidateReported = true;

    elapsed = collision;

    elapsed.status =
        TemporalHazardStatus::ElapsedCollisionCandidate;

    lowClearance = clear;

    lowClearance.status =
        TemporalHazardStatus::LowClearance;

    bool passed = true;

    auto check = [&](bool condition, const char* name) {

        std::printf(
            "%s: %s\n",
            condition ? "PASS" : "FAIL",
            name
        );

        passed = passed && condition;
    };

    auto update = [&](
        const TemporalHazardResult& temporal,
        std::uint64_t sequence,
        double time
    ) {

        return persistence.update(
            temporal,
            sequence,
            sequence,
            time,
            time
        );
    };

    check(
        update(unknown, 0, 0.0).status ==
            Status::Unknown,
        "Startup remains unknown"
    );

    check(
        update(clear, 1, 0.1).status ==
            Status::NoDetectedOverlap,
        "Fresh initial clear assessment"
    );

    check(
        update(collision, 2, 0.2).collisionLatched,
        "Collision evidence latches"
    );

    check(
        update(elapsed, 2, 0.3).collisionLatched,
        "Elapsed collision preserves latch"
    );

    check(
        update(unknown, 3, 0.4).status ==
            Status::CollisionLatchedUnknown,
        "Input loss preserves collision latch"
    );

    check(
        update(clear, 4, 0.5).clearConfirmations == 1,
        "First independent recovery assessment"
    );

    check(
        persistence.update(
            clear, 4, 4, 0.5, 0.55
        ).clearConfirmations == 1,
        "Duplicate assessment cannot advance recovery"
    );

    check(
        persistence.update(
            clear, 4, 5, 0.56, 0.56
        ).clearConfirmations == 1,
        "New scan without new prediction is insufficient"
    );

    check(
        update(clear, 5, 0.6).clearConfirmations == 2,
        "Second independent recovery assessment"
    );

    check(
        update(lowClearance, 6, 0.7)
            .clearConfirmations == 0,
        "Low clearance interrupts recovery"
    );

    check(
        update(clear, 7, 0.8).clearConfirmations == 1,
        "Recovery restarts"
    );

    check(
        update(clear, 8, 0.9).clearConfirmations == 2,
        "Second recovery confirmation"
    );

    check(
        update(collision, 9, 1.0)
            .clearConfirmations == 0,
        "Renewed collision cancels recovery"
    );

    check(
        update(clear, 10, 1.1).collisionLatched,
        "Latch retained during recovery"
    );

    check(
        update(clear, 11, 1.15).collisionLatched,
        "Second clear assessment retains latch"
    );

    check(
        update(clear, 12, 1.2).collisionLatched,
        "Minimum recovery duration enforced"
    );

    check(
        update(clear, 13, 1.3).status ==
            Status::NoDetectedOverlap &&
        !persistence.latest().collisionLatched,
        "Independent fresh evidence releases latch"
    );

    update(collision, 14, 1.4);

    check(
        persistence.update(
            clear, 15, 15, 1.2, 1.2
        ).collisionLatched,
        "Backward timestamp cannot clear latch"
    );

    persistence.reset();

    check(
        !persistence.latest().collisionLatched &&
        persistence.latest().status == Status::Unknown,
        "Explicit simulation reset clears session state"
    );

    std::printf(
        "\nHAZARD PERSISTENCE VALIDATION %s\n",
        passed ? "PASSED" : "FAILED"
    );

    return passed;
}
