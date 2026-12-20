#pragma once

#include "geometry/TemporalHazardAssessment.h"

#include <cstdio>
#include <limits>

inline bool runTemporalHazardCases()
{
    using namespace f1;

    using Status = TemporalHazardStatus;

    TemporalHazardAssessment evaluator;

    PredictiveRiskResult risk{};

    risk.valid = true;
    risk.complete = true;
    risk.geometryConsistent = true;
    risk.assessmentTimestamp = 10.0;

    auto& coarse = risk.collisionTime.coarse;

    coarse.valid = true;
    coarse.complete = true;
    coarse.predictionTimestamp = 10.0;
    coarse.obstacleTimestamp = 10.0;

    bool passed = true;

    auto check = [&](bool condition, const char* name) {

        std::printf(
            "%s: %s\n",
            condition ? "PASS" : "FAIL",
            name
        );

        passed = passed && condition;
    };

    risk.status = PredictiveRiskStatus::NoDetectedOverlap;

    check(
        evaluator.evaluate(risk, 10.0)
            .noDetectedOverlap(),
        "Complete fresh assessment"
    );

    risk.complete = false;

    check(
        evaluator.evaluate(risk, 10.0).status ==
            Status::Unknown,
        "Incomplete assessment remains unknown"
    );

    risk.complete = true;

    risk.status = PredictiveRiskStatus::LowClearance;

    check(
        evaluator.evaluate(risk, 10.0).status ==
            Status::LowClearance,
        "Low-clearance hazard"
    );

    risk.status = PredictiveRiskStatus::CollisionCandidate;

    coarse.status =
        PredictiveCollisionStatus::PredictedCollision;

    risk.refinedIntervalAvailable = true;
    risk.collisionTime.valid = true;
    risk.collisionTime.lowerTime = 0.05;
    risk.collisionTime.upperTime = 0.10;

    check(
        evaluator.evaluate(risk, 10.01).status ==
            Status::FutureCollision,
        "Future collision interval"
    );

    check(
        evaluator.evaluate(risk, 10.075).status ==
            Status::CollisionWindowActive,
        "Active collision interval"
    );

    check(
        evaluator.evaluate(risk, 10.05).status ==
            Status::CollisionWindowActive,
        "Collision interval lower boundary"
    );

    check(
        evaluator.evaluate(risk, 10.10).status ==
            Status::CollisionWindowActive,
        "Collision interval upper boundary"
    );

    const auto elapsed =
        evaluator.evaluate(risk, 10.12);

    check(
        elapsed.status ==
            Status::ElapsedCollisionCandidate &&
        elapsed.hasHazard() &&
        !elapsed.noDetectedOverlap() &&
        elapsed.upperFromNow < 0.0,
        "Elapsed collision remains a hazard"
    );

    const auto stale =
        evaluator.evaluate(risk, 10.20);

    check(
        stale.status == Status::Unknown &&
        stale.candidateReported &&
        !stale.noDetectedOverlap(),
        "Stale obstacle rejection preserves candidate evidence"
    );

    check(
        evaluator.evaluate(risk, 10.26, 0.25, 0.50)
            .status == Status::Unknown,
        "Stale prediction rejection"
    );

    check(
        evaluator.evaluate(risk, 9.99).status ==
            Status::Unknown,
        "Future-dated assessment rejection"
    );

    risk.complete = false;

    check(
        evaluator.evaluate(risk, 10.01).hasHazard(),
        "Incomplete scan preserves detected hazard"
    );

    risk.complete = true;

    risk.refinedIntervalAvailable = false;

    coarse.collisionStartTime = 0.04;
    coarse.collisionEndTime = 0.12;

    const auto fallback =
        evaluator.evaluate(risk, 10.01);

    check(
        fallback.status == Status::FutureCollision &&
        fallback.intervalAvailable &&
        !fallback.refined,
        "Coarse collision interval fallback"
    );

    risk.refinedIntervalAvailable = true;

    risk.collisionTime.lowerTime =
        std::numeric_limits<double>::quiet_NaN();

    check(
        evaluator.evaluate(risk, 10.01).status ==
            Status::UnresolvedCollision,
        "Non-finite interval remains unresolved"
    );

    risk.collisionTime.lowerTime = 0.12;
    risk.collisionTime.upperTime = 0.05;

    check(
        evaluator.evaluate(risk, 10.01).status ==
            Status::UnresolvedCollision,
        "Reversed interval remains unresolved"
    );

    risk.status =
        PredictiveRiskStatus::InitialOverlap;

    check(
        evaluator.evaluate(risk, 10.01).status ==
            Status::InitialOverlap,
        "Initial overlap remains a hazard"
    );

    risk.valid = false;

    check(
        evaluator.evaluate(risk, 10.01).status ==
            Status::UnresolvedCollision,
        "Invalid collision assessment is not reported clear"
    );

    std::printf(
        "\nTEMPORAL HAZARD VALIDATION %s\n",
        passed ? "PASSED" : "FAILED"
    );

    return passed;
}
