#pragma once

#include "CorridorMapValidator.h"
#include "CorridorCoverage.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>
#include <cstdlib>
#include <cstring>
#include <utility>

struct CorridorMapExtractionStatistics
{
    std::size_t inputSections = 0;
    std::size_t selectedSections = 0;

    std::size_t freshSections = 0;
    std::size_t historicalSections = 0;

    std::size_t candidateTests = 0;
    std::size_t geometryRejected = 0;
    std::size_t obstacleRejected = 0;
    std::size_t overlapRejected = 0;

    std::size_t seedCandidates = 0;
    std::size_t seedsEvaluated = 0;

    std::size_t hypothesesExpanded = 0;
    std::size_t hypothesesGenerated = 0;
    std::size_t hypothesesPruned = 0;

    std::size_t peakBeamWidth = 0;

    double selectedScore = 0.0;


    std::size_t vertices = 0;
    std::size_t triangles = 0;

    double forwardCoverage = 0.0;
    double minWidth = 0.0;
    double maxWidth = 0.0;

    double oldestAge = 0.0;
    double meanConfidence = 0.0;
    double processingTimeMs = 0.0;

    bool valid = false;

    const char* stopReason = "EMPTY";
};

struct CorridorMapExtractionResult
{
    GroundSurfaceMesh mesh;

    std::vector<ValidatedCorridorObservation>
        sections;

    CorridorMapExtractionStatistics statistics;
};

class CorridorMapExtractor
{
public:

    using Observation =
        ValidatedCorridorObservation;

    using PointCloud =
        PointCloudConverter::PointCloud;

    static constexpr double kPreferredSpacing = 2.0;
    static constexpr double kMinSpacing = 0.8;
    static constexpr double kMaxSpacing = 3.0;

    static constexpr double kMaxWidthError = 0.15;

    static constexpr double kMaxHeadingChange =
        30.0 * 3.14159265358979323846 / 180.0;

    static constexpr double kMaxCoverage = 60.0;

    static constexpr double kMaxSeedDistance = 3.0;

    static constexpr std::size_t kMaxSections = 31;


    // F1_MULTI_HYPOTHESIS_EXTRACTION

    static constexpr std::size_t kMaxSeeds = 5;
    static constexpr std::size_t kBeamWidth = 6;
    static constexpr std::size_t kMaxBranches = 3;

    bool extract(

        const std::vector<Observation>& observations,

        const PointCloud& nonGround,

        const GroundStatistics& ground,

        CorridorMapExtractionResult& output

    ) const
    {
        static const bool enabled = []() {

            const char* value =
                std::getenv(
                    "F1_LIDAR_MAP_BEAM_SEARCH"
                );

            return value &&
                std::strcmp(value, "1") == 0;
        }();

        if (!enabled) {

            return extractGreedy(
                observations,
                nonGround,
                ground,
                output
            );
        }

        return extractBeam(
            observations,
            nonGround,
            ground,
            output
        );
    }

    bool extractGreedy(

        const std::vector<Observation>& observations,

        const PointCloud& nonGround,

        const GroundStatistics& ground,

        CorridorMapExtractionResult& output

    ) const
    {
        using Clock =
            std::chrono::steady_clock;

        const auto started = Clock::now();

        output = CorridorMapExtractionResult{};

        auto& stats = output.statistics;

        stats.inputSections =
            observations.size();

        const auto finish = [&]() {

            stats.selectedSections =
                output.sections.size();

            stats.vertices =
                output.mesh.vertices.size();

            stats.triangles =
                output.mesh.indices.size() / 3;

            output.mesh.statistics.vertices =
                stats.vertices;

            output.mesh.statistics.triangles =
                stats.triangles;

            output.mesh.statistics.valid =

                stats.selectedSections >= 2 &&

                !output.mesh.indices.empty();

            stats.forwardCoverage =
                CorridorCoverage::forward(
                    output.mesh
                );

            stats.valid =

                output.mesh.statistics.valid &&

                stats.forwardCoverage > 0.0;

            output.mesh.statistics.valid =
                stats.valid;

            if (!output.sections.empty()) {

                stats.minWidth =
                    std::numeric_limits<double>::max();

                for (const auto& section :
                     output.sections) {

                    if (section.fresh) {

                        ++stats.freshSections;

                    } else {

                        ++stats.historicalSections;
                    }

                    stats.minWidth =
                        std::min(
                            stats.minWidth,
                            section.width
                        );

                    stats.maxWidth =
                        std::max(
                            stats.maxWidth,
                            section.width
                        );

                    stats.oldestAge =
                        std::max(
                            stats.oldestAge,
                            section.age
                        );

                    stats.meanConfidence +=
                        section.confidence;
                }

                stats.meanConfidence /=
                    output.sections.size();
            }

            stats.processingTimeMs =
                std::chrono::duration<
                    double, std::milli
                >(
                    Clock::now() - started
                ).count();

            return stats.valid;
        };

        // ==================================
        // 1. Validate extraction context
        // ==================================

        if (!ground.groundDetected ||

            !std::isfinite(ground.planeA) ||

            !std::isfinite(ground.planeB) ||

            !std::isfinite(ground.planeC) ||

            !std::isfinite(ground.planeD) ||

            std::abs(ground.planeC) < 1e-6) {

            stats.stopReason = "INVALID_GROUND";

            return finish();
        }

        if (observations.size() < 2) {

            stats.stopReason =
                "INSUFFICIENT_OBSERVATIONS";

            return finish();
        }

        // ==================================
        // 2. Collect current obstacle points
        // ==================================

        std::vector<Vec2> obstacles;

        obstacles.reserve(nonGround.size());

        for (const auto& point : nonGround) {

            if (!std::isfinite(point.x) ||

                !std::isfinite(point.y) ||

                !std::isfinite(point.z)) {

                continue;
            }

            const double groundZ = -(

                ground.planeA * point.x +

                ground.planeB * point.y +

                ground.planeD

            ) / ground.planeC;

            const double height =
                point.z - groundZ;

            if (height >= 0.20 &&
                height <= 3.0) {

                obstacles.push_back({

                    point.x,

                    point.y
                });
            }
        }

        // ==================================
        // 3. Find a current-scan seed
        // ==================================

        std::size_t seed =
            observations.size();

        double bestSeedScore =
            std::numeric_limits<double>::max();

        for (std::size_t i = 0;

             i < observations.size();

             ++i) {

            const auto& candidate =
                observations[i];

            if (!validObservation(candidate) ||

                !candidate.fresh) {

                continue;
            }

            const auto centre =
                centreOf(candidate);

            const double distance =
                std::hypot(
                    centre.x,
                    centre.y
                );

            if (distance > kMaxSeedDistance ||

                centre.x < -1.5 ||

                std::abs(candidate.heading) >
                    kMaxHeadingChange) {

                continue;
            }

            const double score =

                distance +

                2.0 *
                    std::abs(candidate.heading) -

                0.5 *
                    candidate.confidence;

            if (score < bestSeedScore) {

                seed = i;

                bestSeedScore = score;
            }
        }

        if (seed == observations.size()) {

            stats.stopReason =
                "NO_FRESH_SEED";

            return finish();
        }

        std::vector<bool> used(

            observations.size(),

            false
        );

        std::vector<Quad> acceptedQuads;

        output.sections.push_back(
            observations[seed]
        );

        appendSection(

            output.mesh,

            observations[seed]
        );

        used[seed] = true;

        double accumulatedLength = 0.0;

        // ==================================
        // 4. Incrementally connect sections
        // ==================================

        stats.stopReason = "SECTION_LIMIT";

        while (output.sections.size() <
               kMaxSections) {

            const auto& previous =
                output.sections.back();

            const auto previousCentre =
                centreOf(previous);

            std::size_t best =
                observations.size();

            double bestScore =
                std::numeric_limits<double>::max();

            double bestDistance = 0.0;

            Quad bestQuad{};

            for (std::size_t i = 0;

                 i < observations.size();

                 ++i) {

                if (used[i]) {

                    continue;
                }

                const auto& candidate =
                    observations[i];

                if (!validObservation(
                        candidate
                    )) {

                    continue;
                }

                const auto centre =
                    centreOf(candidate);

                const double dx =

                    centre.x -
                    previousCentre.x;

                const double dy =

                    centre.y -
                    previousCentre.y;

                const double distance =
                    std::hypot(dx, dy);

                if (distance < kMinSpacing ||

                    distance > kMaxSpacing) {

                    continue;
                }

                ++stats.candidateTests;

                // Never exceed the spatial limit.

                if (accumulatedLength + distance >
                    kMaxCoverage) {

                    continue;
                }

                const double headingChange =

                    angleDifference(

                        candidate.heading,

                        previous.heading
                    );

                const double widthError =

                    std::abs(

                        candidate.width -

                        previous.width

                    ) / previous.width;

                const double travelHeading =
                    std::atan2(dy, dx);

                const double travelError =

                    angleDifference(

                        travelHeading,

                        previous.heading
                    );

                const double candidateTravelError =

                    angleDifference(

                        travelHeading,

                        candidate.heading
                    );

                if (headingChange >
                        kMaxHeadingChange ||

                    travelError >
                        kMaxHeadingChange ||

                    candidateTravelError >
                        kMaxHeadingChange ||

                    widthError >
                        kMaxWidthError) {

                    ++stats.geometryRejected;

                    continue;
                }

                const Quad quad = {

                    toXY(previous.left),

                    toXY(previous.right),

                    toXY(candidate.right),

                    toXY(candidate.left)
                };

                // ==========================
                // 5. Reject folded geometry
                // ==========================

                if (!convexQuad(quad)) {

                    ++stats.geometryRejected;

                    continue;
                }

                // ==========================
                // 6. Check the entire quad
                // against current obstacles
                // ==========================

                if (containsObstacle(

                        quad,

                        obstacles
                    )) {

                    ++stats.obstacleRejected;

                    continue;
                }

                // ==========================
                // 7. Reject overlapping mesh
                // ==========================

                bool overlap = false;

                for (const auto& oldQuad :
                     acceptedQuads) {

                    if (positiveOverlap(
                            quad,
                            oldQuad
                        )) {

                        overlap = true;

                        break;
                    }
                }

                if (overlap) {

                    ++stats.overlapRejected;

                    continue;
                }

                // ==========================
                // 8. Rank candidate sections
                // ==========================

                const double score =

                    1.0 *
                        std::abs(

                            distance -
                            kPreferredSpacing
                        ) +

                    3.0 * headingChange +

                    2.0 * travelError +

                    4.0 * widthError +

                    4.0 * candidate.age +

                    (candidate.fresh
                        ? 0.0
                        : 0.30) -

                    0.5 *
                        candidate.confidence;

                if (score < bestScore) {

                    best = i;

                    bestScore = score;

                    bestDistance = distance;

                    bestQuad = quad;
                }
            }

            if (best == observations.size()) {

                stats.stopReason =
                    "NO_VALID_CONTINUATION";

                break;
            }

            const auto& selected =
                observations[best];

            appendSection(

                output.mesh,

                selected
            );

            output.sections.push_back(
                selected
            );

            acceptedQuads.push_back(
                bestQuad
            );

            used[best] = true;

            accumulatedLength +=
                bestDistance;
        }

        return finish();
    }

private:

    struct Vec2
    {
        double x = 0.0;
        double y = 0.0;
    };

    using Quad =
        std::array<Vec2, 4>;

    struct SeedCandidate
    {
        std::size_t index = 0;

        double score = 0.0;
    };

    struct BranchCandidate
    {
        std::size_t index = 0;

        double distance = 0.0;

        double cost = 0.0;

        Quad quad{};
    };

    struct Hypothesis
    {
        std::vector<std::size_t> path;

        std::vector<Quad> quads;

        double length = 0.0;

        double accumulatedCost = 0.0;

        double confidenceSum = 0.0;

        double historicalAgeSum = 0.0;

        double seedCost = 0.0;

        double seedDistance = 0.0;

        double score = 0.0;
    };

    static double hypothesisScore(
        const Hypothesis& h)
    {
        if (h.path.empty()) {
            return -1e9;
        }

        const double count =
            static_cast<double>(
                h.path.size()
            );

        return

            h.length -

            h.seedDistance -

            0.5 * h.seedCost -

            0.35 * h.accumulatedCost +

            2.0 * h.confidenceSum / count -

            3.0 * h.historicalAgeSum / count;
    }

    static bool betterHypothesis(

        const Hypothesis& a,

        const Hypothesis& b)
    {
        if (a.score != b.score) {
            return a.score > b.score;
        }

        if (a.length != b.length) {
            return a.length > b.length;
        }

        return a.path < b.path;
    }

    bool extractBeam(

        const std::vector<Observation>& observations,

        const PointCloud& nonGround,

        const GroundStatistics& ground,

        CorridorMapExtractionResult& output

    ) const
    {
        using Clock =
            std::chrono::steady_clock;

        const auto started =
            Clock::now();

        output =
            CorridorMapExtractionResult{};

        auto& stats =
            output.statistics;

        stats.inputSections =
            observations.size();

        const auto finish = [&]() {

            stats.selectedSections =
                output.sections.size();

            stats.vertices =
                output.mesh.vertices.size();

            stats.triangles =
                output.mesh.indices.size() / 3;

            output.mesh.statistics.vertices =
                stats.vertices;

            output.mesh.statistics.triangles =
                stats.triangles;

            output.mesh.statistics.valid =

                output.sections.size() >= 2 &&

                !output.mesh.indices.empty();

            stats.forwardCoverage =
                CorridorCoverage::forward(
                    output.mesh
                );

            stats.valid =

                output.mesh.statistics.valid &&

                stats.forwardCoverage > 0.0;

            output.mesh.statistics.valid =
                stats.valid;

            if (!output.sections.empty()) {

                stats.minWidth =
                    std::numeric_limits<double>::max();

                for (const auto& section :
                     output.sections) {

                    if (section.fresh) {

                        ++stats.freshSections;

                    } else {

                        ++stats.historicalSections;
                    }

                    stats.minWidth =
                        std::min(
                            stats.minWidth,
                            section.width
                        );

                    stats.maxWidth =
                        std::max(
                            stats.maxWidth,
                            section.width
                        );

                    stats.oldestAge =
                        std::max(
                            stats.oldestAge,
                            section.age
                        );

                    stats.meanConfidence +=
                        section.confidence;
                }

                stats.meanConfidence /=
                    output.sections.size();
            }

            stats.processingTimeMs =

                std::chrono::duration<
                    double, std::milli
                >(
                    Clock::now() - started
                ).count();

            return stats.valid;
        };

        // ==================================
        // A. Validate extraction context
        // ==================================

        if (!ground.groundDetected ||

            !std::isfinite(ground.planeA) ||

            !std::isfinite(ground.planeB) ||

            !std::isfinite(ground.planeC) ||

            !std::isfinite(ground.planeD) ||

            std::abs(ground.planeC) < 1e-6) {

            stats.stopReason =
                "INVALID_GROUND";

            return finish();
        }

        if (observations.size() < 2) {

            stats.stopReason =
                "INSUFFICIENT_OBSERVATIONS";

            return finish();
        }

        // ==================================
        // B. Current obstacle measurements
        // ==================================

        std::vector<Vec2> obstacles;

        obstacles.reserve(nonGround.size());

        for (const auto& point : nonGround) {

            if (!std::isfinite(point.x) ||

                !std::isfinite(point.y) ||

                !std::isfinite(point.z)) {

                continue;
            }

            const double groundZ = -(

                ground.planeA * point.x +

                ground.planeB * point.y +

                ground.planeD

            ) / ground.planeC;

            const double height =
                point.z - groundZ;

            if (height >= 0.20 &&
                height <= 3.0) {

                obstacles.push_back({

                    point.x,

                    point.y
                });
            }
        }

        // ==================================
        // C. Collect multiple fresh seeds
        // ==================================

        std::vector<SeedCandidate> seeds;

        for (std::size_t i = 0;

             i < observations.size();

             ++i) {

            const auto& candidate =
                observations[i];

            if (!validObservation(candidate) ||

                !candidate.fresh) {

                continue;
            }

            const auto centre =
                centreOf(candidate);

            const double distance =
                std::hypot(
                    centre.x,
                    centre.y
                );

            if (distance > kMaxSeedDistance ||

                centre.x < -1.5 ||

                std::abs(candidate.heading) >
                    kMaxHeadingChange) {

                continue;
            }

            const double score =

                distance +

                2.0 *
                    std::abs(candidate.heading) -

                0.5 *
                    candidate.confidence;

            seeds.push_back({
                i,
                score
            });
        }

        stats.seedCandidates =
            seeds.size();

        std::sort(

            seeds.begin(),

            seeds.end(),

            [](const auto& a,
               const auto& b) {

                if (a.score != b.score) {
                    return a.score < b.score;
                }

                return a.index < b.index;
            }
        );

        if (seeds.size() > kMaxSeeds) {

            seeds.resize(kMaxSeeds);
        }

        if (seeds.empty()) {

            stats.stopReason =
                "NO_FRESH_SEED";

            return finish();
        }

        stats.seedsEvaluated =
            seeds.size();

        // ==================================
        // D. Initialize independent paths
        // ==================================

        std::vector<Hypothesis> beam;

        for (const auto& seed : seeds) {

            Hypothesis h;

            const auto& observation =
                observations[seed.index];

            h.path.push_back(seed.index);

            h.confidenceSum =
                observation.confidence;

            h.seedCost =
                seed.score;

            const auto centre =
                centreOf(observation);

            h.seedDistance =
                std::hypot(
                    centre.x,
                    centre.y
                );

            h.score =
                hypothesisScore(h);

            beam.push_back(
                std::move(h)
            );
        }

        stats.peakBeamWidth =
            beam.size();

        Hypothesis best;

        bool bestValid = false;

        double bestFinalScore = -1e9;

        // ==================================
        // E. Bounded multi-hypothesis search
        // ==================================

        for (std::size_t depth = 1;

             depth < kMaxSections &&
                 !beam.empty();

             ++depth) {

            std::vector<Hypothesis> next;

            next.reserve(
                kBeamWidth * kMaxBranches
            );

            for (const auto& h : beam) {

                ++stats.hypothesesExpanded;

                const auto& previous =

                    observations[
                        h.path.back()
                    ];

                const auto previousCentre =
                    centreOf(previous);

                std::vector<BranchCandidate>
                    branches;

                for (std::size_t i = 0;

                     i < observations.size();

                     ++i) {

                    // No observation may be
                    // reused in one hypothesis.

                    if (std::find(

                            h.path.begin(),

                            h.path.end(),

                            i

                        ) != h.path.end()) {

                        continue;
                    }

                    const auto& candidate =
                        observations[i];

                    if (!validObservation(
                            candidate
                        )) {

                        continue;
                    }

                    const auto centre =
                        centreOf(candidate);

                    const double dx =

                        centre.x -
                        previousCentre.x;

                    const double dy =

                        centre.y -
                        previousCentre.y;

                    const double distance =
                        std::hypot(dx, dy);

                    if (distance < kMinSpacing ||

                        distance > kMaxSpacing ||

                        h.length + distance >
                            kMaxCoverage) {

                        continue;
                    }

                    ++stats.candidateTests;

                    const double headingChange =

                        angleDifference(

                            candidate.heading,

                            previous.heading
                        );

                    const double widthError =

                        std::abs(

                            candidate.width -
                            previous.width

                        ) / previous.width;

                    const double travelHeading =
                        std::atan2(dy, dx);

                    const double travelError =

                        angleDifference(

                            travelHeading,

                            previous.heading
                        );

                    const double candidateError =

                        angleDifference(

                            travelHeading,

                            candidate.heading
                        );

                    if (headingChange >
                            kMaxHeadingChange ||

                        travelError >
                            kMaxHeadingChange ||

                        candidateError >
                            kMaxHeadingChange ||

                        widthError >
                            kMaxWidthError) {

                        ++stats.geometryRejected;

                        continue;
                    }

                    const Quad quad = {

                        toXY(previous.left),

                        toXY(previous.right),

                        toXY(candidate.right),

                        toXY(candidate.left)
                    };

                    if (!convexQuad(quad)) {

                        ++stats.geometryRejected;

                        continue;
                    }

                    if (containsObstacle(

                            quad,

                            obstacles
                        )) {

                        ++stats.obstacleRejected;

                        continue;
                    }

                    bool overlap = false;

                    for (const auto& oldQuad :
                         h.quads) {

                        if (positiveOverlap(
                                quad,
                                oldQuad
                            )) {

                            overlap = true;

                            break;
                        }
                    }

                    if (overlap) {

                        ++stats.overlapRejected;

                        continue;
                    }

                    const double cost =

                        std::abs(

                            distance -
                            kPreferredSpacing
                        ) +

                        3.0 * headingChange +

                        2.0 * travelError +

                        4.0 * widthError +

                        4.0 * candidate.age +

                        (candidate.fresh
                            ? 0.0
                            : 0.30) -

                        0.5 *
                            candidate.confidence;

                    branches.push_back({

                        i,

                        distance,

                        cost,

                        quad
                    });
                }

                // ==========================
                // F. Retain alternative
                // continuation branches
                // ==========================

                std::sort(

                    branches.begin(),

                    branches.end(),

                    [](const auto& a,
                       const auto& b) {

                        if (a.cost != b.cost) {

                            return a.cost < b.cost;
                        }

                        return a.index < b.index;
                    }
                );

                if (branches.size() >
                    kMaxBranches) {

                    stats.hypothesesPruned +=

                        branches.size() -
                        kMaxBranches;

                    branches.resize(
                        kMaxBranches
                    );
                }

                for (const auto& branch :
                     branches) {

                    Hypothesis child = h;

                    const auto& candidate =
                        observations[
                            branch.index
                        ];

                    child.path.push_back(
                        branch.index
                    );

                    child.quads.push_back(
                        branch.quad
                    );

                    child.length +=
                        branch.distance;

                    child.accumulatedCost +=
                        branch.cost;

                    child.confidenceSum +=
                        candidate.confidence;

                    child.historicalAgeSum +=
                        candidate.age;

                    child.score =
                        hypothesisScore(child);

                    ++stats.hypothesesGenerated;

                    // ======================
                    // G. Evaluate real
                    // connected coverage
                    // ======================

                    GroundSurfaceMesh candidateMesh;

                    for (const auto index :
                         child.path) {

                        appendSection(

                            candidateMesh,

                            observations[index]
                        );
                    }

                    candidateMesh.statistics.valid =
                        child.path.size() >= 2;

                    const double coverage =
                        CorridorCoverage::forward(
                            candidateMesh
                        );

                    const double finalScore =

                        child.score -

                        child.length +

                        coverage;

                    if (coverage > 0.0 &&

                        (!bestValid ||

                         finalScore >
                            bestFinalScore)) {

                        best = child;

                        bestFinalScore =
                            finalScore;

                        bestValid = true;
                    }

                    next.push_back(
                        std::move(child)
                    );
                }
            }

            // ==============================
            // H. Keep strongest hypotheses
            // ==============================

            std::sort(

                next.begin(),

                next.end(),

                betterHypothesis
            );

            if (next.size() >
                kBeamWidth) {

                stats.hypothesesPruned +=

                    next.size() -
                    kBeamWidth;

                next.resize(kBeamWidth);
            }

            stats.peakBeamWidth =

                std::max(

                    stats.peakBeamWidth,

                    next.size()
                );

            beam =
                std::move(next);
        }

        // ==================================
        // I. Export strongest valid path
        // ==================================

        if (!bestValid) {

            stats.stopReason =
                "NO_VALID_HYPOTHESIS";

            return finish();
        }

        for (const auto index :
             best.path) {

            const auto& observation =
                observations[index];

            output.sections.push_back(
                observation
            );

            appendSection(

                output.mesh,

                observation
            );
        }

        stats.selectedScore =
            bestFinalScore;

        stats.stopReason =
            "BEST_HYPOTHESIS";

        return finish();
    }



    static Vec2 toXY(
        const GroundSurfaceVertex& vertex)
    {
        return {

            vertex.x,

            vertex.y
        };
    }

    static Vec2 centreOf(
        const Observation& observation)
    {
        return {

            0.5 * (

                observation.left.x +

                observation.right.x
            ),

            0.5 * (

                observation.left.y +

                observation.right.y
            )
        };
    }

    static double angleDifference(

        double a,

        double b)
    {
        return std::abs(

            std::remainder(

                a - b,

                2.0 *
                    3.14159265358979323846
            )
        );
    }

    static bool finiteVertex(
        const GroundSurfaceVertex& v)
    {
        return

            std::isfinite(v.x) &&

            std::isfinite(v.y) &&

            std::isfinite(v.z) &&

            std::isfinite(v.confidence);
    }

    static bool validObservation(
        const Observation& observation)
    {
        return

            finiteVertex(observation.left) &&

            finiteVertex(observation.right) &&

            std::isfinite(
                observation.heading
            ) &&

            std::isfinite(
                observation.width
            ) &&

            std::isfinite(
                observation.age
            ) &&

            std::isfinite(
                observation.confidence
            ) &&

            observation.width >= 3.0 &&

            observation.width <= 40.0 &&

            observation.age >= 0.0 &&

            observation.age <= 0.35 &&

            observation.confidence >= 0.15f;
    }

    static double cross(

        const Vec2& a,

        const Vec2& b,

        const Vec2& c)
    {
        return

            (b.x - a.x) *
                (c.y - a.y) -

            (b.y - a.y) *
                (c.x - a.x);
    }

    // Both triangles must belong to a
    // consistently oriented convex quad.

    static bool convexQuad(
        const Quad& quad)
    {
        for (std::size_t i = 0;

             i < 4;

             ++i) {

            if (cross(

                    quad[i],

                    quad[(i + 1) % 4],

                    quad[(i + 2) % 4]

                ) <= 1e-6) {

                return false;
            }
        }

        return true;
    }

    static bool containsObstacle(

        const Quad& quad,

        const std::vector<Vec2>& obstacles)
    {
        double minX = quad[0].x;
        double maxX = quad[0].x;

        double minY = quad[0].y;
        double maxY = quad[0].y;

        for (const auto& vertex : quad) {

            minX = std::min(minX, vertex.x);
            maxX = std::max(maxX, vertex.x);

            minY = std::min(minY, vertex.y);
            maxY = std::max(maxY, vertex.y);
        }

        for (const auto& point : obstacles) {

            if (point.x < minX ||

                point.x > maxX ||

                point.y < minY ||

                point.y > maxY) {

                continue;
            }

            bool inside = true;

            for (std::size_t i = 0;

                 i < 4;

                 ++i) {

                if (cross(

                        quad[i],

                        quad[(i + 1) % 4],

                        point

                    ) < -1e-6) {

                    inside = false;

                    break;
                }
            }

            if (inside) {

                return true;
            }
        }

        return false;
    }

    // ======================================
    // Separating Axis Theorem
    //
    // Adjacent quads may share an edge,
    // but must not overlap in area.
    // ======================================

    static bool positiveOverlap(

        const Quad& a,

        const Quad& b)
    {
        for (int polygon = 0;

             polygon < 2;

             ++polygon) {

            const auto& quad =

                polygon == 0 ? a : b;

            for (std::size_t i = 0;

                 i < 4;

                 ++i) {

                const auto& p = quad[i];

                const auto& q =
                    quad[(i + 1) % 4];

                double nx = -(q.y - p.y);

                double ny = q.x - p.x;

                const double length =
                    std::hypot(nx, ny);

                if (length < 1e-9) {

                    continue;
                }

                nx /= length;

                ny /= length;

                double minA =
                    std::numeric_limits<double>::max();

                double maxA = -minA;

                double minB =
                    std::numeric_limits<double>::max();

                double maxB = -minB;

                for (const auto& v : a) {

                    const double projection =

                        v.x * nx +

                        v.y * ny;

                    minA =
                        std::min(minA, projection);

                    maxA =
                        std::max(maxA, projection);
                }

                for (const auto& v : b) {

                    const double projection =

                        v.x * nx +

                        v.y * ny;

                    minB =
                        std::min(minB, projection);

                    maxB =
                        std::max(maxB, projection);
                }

                const double overlap =

                    std::min(maxA, maxB) -

                    std::max(minA, minB);

                // Shared edges are allowed.

                if (overlap <= 1e-5) {

                    return false;
                }
            }
        }

        return true;
    }

    // ======================================
    // Preserve existing GPU mesh topology
    // ======================================

    static void appendSection(

        GroundSurfaceMesh& mesh,

        const Observation& observation)
    {
        const auto index =
            static_cast<std::uint32_t>(
                mesh.vertices.size()
            );

        mesh.vertices.push_back(
            observation.left
        );

        mesh.vertices.push_back(
            observation.right
        );

        if (index >= 2) {

            const auto base = index - 2;

            mesh.indices.insert(

                mesh.indices.end(),

                {

                    base,

                    base + 1,

                    base + 2,

                    base + 1,

                    base + 3,

                    base + 2
                }
            );
        }
    }
};
