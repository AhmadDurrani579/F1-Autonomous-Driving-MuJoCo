#pragma once

#include "planning/LocalAvoidanceTrajectory.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>

inline bool runAvoidanceTrajectoryCases()
{
    using namespace f1;

    bool passed = true;

    auto check = [&](bool condition, const char* name) {

        std::printf(
            "%s: %s\n",
            condition ? "PASS" : "FAIL",
            name
        );

        passed = passed && condition;
    };

    auto near = [](double a, double b) {

        return std::abs(a - b) < 1e-8;
    };

    AvoidancePathRequest request{};

    const auto left =

        LocalAvoidanceTrajectoryGenerator::generate(
            request
        );

    check(

        left.valid && left.pointCount == 137,

        "Left avoidance trajectory generation"
    );

    if (!left.valid) {

        return false;
    }

    const auto& first = left.points[0];

    const auto& last =
        left.points[left.pointCount - 1];

    check(

        near(first.x, 0.0) &&

        near(first.y, 0.0) &&

        near(first.heading, 0.0) &&

        near(first.curvature, 0.0),

        "Initial position heading and curvature continuity"
    );

    check(

        near(last.x, 34.0) &&

        near(last.y, 0.0) &&

        near(last.heading, 0.0) &&

        near(last.curvature, 0.0),

        "Return to original heading line"
    );

    double maximumOffset = 0.0;

    bool monotonicProgress = true;

    bool monotonicArcLength = true;

    bool steeringValid = true;

    bool finiteGeometry = true;

    for (std::size_t i = 0; i < left.pointCount; ++i) {

        const auto& point = left.points[i];

        maximumOffset = std::max(
            maximumOffset,
            point.lateralOffset
        );

        steeringValid = steeringValid &&

            std::abs(point.steering) <=
                request.steeringLimit;

        finiteGeometry = finiteGeometry &&

            std::isfinite(point.x) &&

            std::isfinite(point.y) &&

            std::isfinite(point.heading) &&

            std::isfinite(point.curvature);

        if (i > 0) {

            monotonicProgress = monotonicProgress &&

                point.forwardProgress >

                    left.points[i - 1].forwardProgress;

            monotonicArcLength = monotonicArcLength &&

                point.arcLength >

                    left.points[i - 1].arcLength;
        }
    }

    check(

        near(maximumOffset, 3.0),

        "Requested lateral offset reached"
    );

    check(

        monotonicProgress && monotonicArcLength,

        "Continuous forward progress"
    );

    check(

        steeringValid &&

        left.maximumSampledSteering <=
            left.conservativeSteeringBound,

        "Analytical and sampled steering constraints"
    );

    check(

        finiteGeometry,

        "Finite path geometry"
    );

    check(

        left.pathLength > 34.0,

        "Arc length includes lateral motion"
    );

    // Transition boundaries at s=13 and s=21.

    check(

        near(left.points[52].curvature, 0.0) &&

        near(left.points[52].heading, 0.0) &&

        near(left.points[84].curvature, 0.0) &&

        near(left.points[84].heading, 0.0),

        "Entry passing and return continuity"
    );

    request.lateralOffset = -3.0;

    const auto right =

        LocalAvoidanceTrajectoryGenerator::generate(
            request
        );

    check(

        right.valid &&

        right.pointCount == left.pointCount,

        "Right avoidance trajectory generation"
    );

    bool symmetry = right.valid;

    if (right.valid) {

        for (std::size_t i = 0; i < left.pointCount; ++i) {

            symmetry = symmetry &&

                near(left.points[i].x, right.points[i].x) &&

                near(left.points[i].y, -right.points[i].y) &&

                near(

                    left.points[i].curvature,

                    -right.points[i].curvature
                );
        }
    }

    check(

        symmetry,

        "Left-right trajectory symmetry"
    );

    request = AvoidancePathRequest{};

    request.x = 100.0;
    request.y = 200.0;

    request.heading = 1.5707963267948966;

    const auto rotated =

        LocalAvoidanceTrajectoryGenerator::generate(
            request
        );

    check(

        rotated.valid &&

        near(rotated.points[52].x, 97.0) &&

        near(rotated.points[52].y, 213.0),

        "World translation and heading transformation"
    );

    request = AvoidancePathRequest{};

    request.entryLength = 6.0;

    check(

        LocalAvoidanceTrajectoryGenerator::generate(

            request

        ).status ==
            AvoidancePathStatus::SteeringLimitExceeded,

        "Infeasible short transition rejection"
    );

    request = AvoidancePathRequest{};

    request.sampleSpacing = 0.01;

    check(

        LocalAvoidanceTrajectoryGenerator::generate(

            request

        ).status ==
            AvoidancePathStatus::CapacityExceeded,

        "Capacity overflow rejection"
    );

    request = AvoidancePathRequest{};

    request.passingLength = 0.0;

    check(

        LocalAvoidanceTrajectoryGenerator::generate(

            request

        ).valid,

        "Zero-length passing section"
    );

    request = AvoidancePathRequest{};

    request.returnLength = 0.0;

    check(

        !LocalAvoidanceTrajectoryGenerator::generate(

            request

        ).valid,

        "Invalid transition length rejection"
    );

    request = AvoidancePathRequest{};

    request.lateralOffset =

        std::numeric_limits<double>::quiet_NaN();

    check(

        !LocalAvoidanceTrajectoryGenerator::generate(

            request

        ).valid,

        "Non-finite offset rejection"
    );

    request = AvoidancePathRequest{};

    constexpr int iterations = 1000;

    const auto start =
        std::chrono::steady_clock::now();

    std::size_t generatedPoints = 0;

    for (int i = 0; i < iterations; ++i) {

        request.lateralOffset =

            i % 2 == 0 ? 3.0 : -3.0;

        const auto candidate =

            LocalAvoidanceTrajectoryGenerator::generate(
                request
            );

        generatedPoints += candidate.pointCount;
    }

    const auto end =
        std::chrono::steady_clock::now();

    const double processingMs =

        std::chrono::duration<double, std::milli>(
            end - start
        ).count();

    check(

        generatedPoints == 137000,

        "Repeated candidate generation"
    );

    std::printf(

        "\n===== AVOIDANCE TRAJECTORY BENCHMARK =====\n"

        "Candidates: %d\n"
        "Points per candidate: %zu\n"
        "Path length: %.6f m\n"
        "Maximum sampled steering: %.6f rad\n"
        "Conservative steering bound: %.6f rad\n"
        "Average generation time: %.6f ms\n",

        iterations,

        left.pointCount,

        left.pathLength,

        left.maximumSampledSteering,

        left.conservativeSteeringBound,

        processingMs / iterations
    );

    std::printf(

        "\nPHASE 65.2 AVOIDANCE TRAJECTORY VALIDATION %s\n",

        passed ? "PASSED" : "FAILED"
    );

    return passed;
}
