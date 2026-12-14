#include <utility>
#include <cstring>
#include <cstdlib>
#pragma once

#include "RoadCorridorEstimator.h"
#include "CurvedBoundaryHistory.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

struct CurvedBoundarySection
{
    double s = 0.0;

    double centerX = 0.0;
    double centerY = 0.0;

    double leftX = 0.0;
    double leftY = 0.0;

    double rightX = 0.0;
    double rightY = 0.0;

    double heading = 0.0;
    double width = 0.0;

    float confidence = 0.0f;

    float leftConfidence = 0.0f;
    float rightConfidence = 0.0f;

    bool leftObserved = false;
    bool rightObserved = false;
};

struct CurvedCorridorResult
{
    std::vector<CurvedBoundarySection> sections;

    GroundSurfaceMesh mesh;

    double forwardCoverage = 0.0;

    double minWidth = 0.0;
    double maxWidth = 0.0;

    double maxCurvature = 0.0;

    double processingTimeMs = 0.0;

    std::size_t candidatePoints = 0;

    std::size_t historicalPoints = 0;

    std::size_t recoveredLeft = 0;
    std::size_t recoveredRight = 0;

    std::size_t expandedSearches = 0;

    // F1_MULTI_HEADING_SEARCH

    // F1_CONTINUOUS_HEADING_SEARCH

    std::size_t headingTrials = 0;

    std::size_t headingRecoveryRounds = 0;

    std::size_t headingAcceptedCorrections = 0;

    std::size_t headingValidTrials = 0;

    bool headingRecovered = false;

    double headingOffsetDeg = 0.0;

    double headingBaselineCoverage = 0.0;

    double headingCoverageGain = 0.0;

    double headingSearchTimeMs = 0.0;

    const char* stopReason = "NOT_STARTED";

    std::vector<CurvedBoundaryObservation>
        observations;

    bool valid = false;
};

class CurvedCorridorEstimator
{
public:

    using PointCloud =
        PointCloudConverter::PointCloud;

    static constexpr double kStep = 2.0;

    static constexpr int kMaxSections = 31;

    static constexpr double kMaxLateral = 20.0;

    static constexpr double kMinWidth = 5.0;
    static constexpr double kMaxWidth = 40.0;

    static constexpr double kWidthTolerance = 0.15;

    static constexpr double kMaxHeadingChange =
        0.349065850398866;

    static constexpr double kSafetyMargin = 0.5;

    static constexpr double kPi =
        3.14159265358979323846;


    bool estimate(
        const PointCloud& cloud,
        const GroundStatistics& ground,
        CurvedCorridorResult& output,

        const std::vector<ProjectedCurvedBoundary>&
            historical = {},

        bool adaptiveSearch = false)
    {
        using Clock = std::chrono::steady_clock;

        const auto start = Clock::now();

        // Each correction is associated with
        // a specific corridor section.

        using Correction =
            std::pair<int, double>;

        std::vector<Correction> corrections;

        estimateSingle(
            cloud,
            ground,
            output,
            historical,
            adaptiveSearch,
            corrections
        );

        const double baselineCoverage =
            output.forwardCoverage;

        static const bool enabled = []() {

            const char* value =
                std::getenv(
                    "F1_LIDAR_MULTI_HEADING"
                );

            return value &&
                std::strcmp(value, "1") == 0;
        }();

        static const bool continuous = []() {

            const char* value =
                std::getenv(
                    "F1_LIDAR_CONTINUOUS_HEADING"
                );

            return value &&
                std::strcmp(value, "1") == 0;
        }();

        output.headingTrials = 0;
        output.headingValidTrials = 0;

        output.headingRecoveryRounds = 0;
        output.headingAcceptedCorrections = 0;

        output.headingRecovered = false;
        output.headingOffsetDeg = 0.0;

        output.headingBaselineCoverage =
            baselineCoverage;

        output.headingCoverageGain = 0.0;
        output.headingSearchTimeMs = 0.0;

        if (!adaptiveSearch ||
            !enabled ||
            output.forwardCoverage >= 20.0) {

            return output.valid;
        }

        const auto recoveryStart =
            Clock::now();

        const int maxRounds =
            continuous ? 5 : 1;

        constexpr double offsets[] = {

            -15.0, 15.0,
            -30.0, 30.0
        };

        std::size_t trials = 0;
        std::size_t validTrials = 0;
        std::size_t rounds = 0;
        std::size_t accepted = 0;

        double lastOffset = 0.0;

        const auto recoverable =
            [](const char* reason)
        {
            return

                std::strcmp(
                    reason,
                    "HEADING_CHANGE"
                ) == 0 ||

                std::strcmp(
                    reason,
                    "LEFT_BOUNDARY_MISSING"
                ) == 0 ||

                std::strcmp(
                    reason,
                    "RIGHT_BOUNDARY_MISSING"
                ) == 0 ||

                std::strcmp(
                    reason,
                    "BOTH_BOUNDARIES_MISSING"
                ) == 0 ||

                std::strcmp(
                    reason,
                    "WIDTH_CHANGE"
                ) == 0 ||

                std::strcmp(
                    reason,
                    "RECOVERY_TURN_LIMIT"
                ) == 0;
        };

        // ==================================
        // Iterative recovery
        // ==================================

        for (int round = 0;
             round < maxRounds;
             ++round) {

            if (output.forwardCoverage >= 20.0 ||
                !recoverable(output.stopReason)) {

                break;
            }

            const std::size_t prefixSections =
                output.sections.size();

            const int retrySection =
                static_cast<int>(
                    prefixSections
                );

            if (retrySection >= kMaxSections) {

                break;
            }

            ++rounds;

            const double currentCoverage =
                output.forwardCoverage;

            double bestScore =
                currentCoverage;

            double bestOffset = 0.0;

            CurvedCorridorResult best;

            bool improved = false;

            for (const double offset : offsets) {

                ++trials;

                auto trialCorrections =
                    corrections;

                trialCorrections.emplace_back(

                    retrySection,

                    offset * kPi / 180.0
                );

                CurvedCorridorResult candidate;

                estimateSingle(
                    cloud,
                    ground,
                    candidate,
                    historical,
                    adaptiveSearch,
                    trialCorrections
                );

                if (!candidate.valid ||

                    candidate.forwardCoverage <
                        currentCoverage + 1.9 ||

                    candidate.sections.size() <=
                        prefixSections) {

                    continue;
                }

                // Preserve the previously
                // accepted corridor geometry.

                bool prefixValid = true;

                for (std::size_t i = 0;
                     i < prefixSections;
                     ++i) {

                    const auto& a =
                        output.sections[i];

                    const auto& b =
                        candidate.sections[i];

                    const double centerError =
                        std::hypot(
                            a.centerX - b.centerX,
                            a.centerY - b.centerY
                        );

                    const double leftError =
                        std::hypot(
                            a.leftX - b.leftX,
                            a.leftY - b.leftY
                        );

                    const double rightError =
                        std::hypot(
                            a.rightX - b.rightX,
                            a.rightY - b.rightY
                        );

                    if (centerError > 1e-5 ||
                        leftError > 1e-5 ||
                        rightError > 1e-5) {

                        prefixValid = false;

                        break;
                    }
                }

                if (!prefixValid) {

                    continue;
                }

                double confidenceSum = 0.0;
                double widthPenalty = 0.0;

                std::size_t confidenceCount = 0;

                for (
                    std::size_t i =
                        prefixSections;

                    i < candidate.sections.size();

                    ++i
                ) {

                    const auto& section =
                        candidate.sections[i];

                    confidenceSum +=
                        section.confidence;

                    ++confidenceCount;

                    if (i > 0) {

                        const double previousWidth =
                            candidate.sections[
                                i - 1
                            ].width;

                        widthPenalty +=
                            std::abs(

                                section.width -
                                previousWidth

                            ) / std::max(
                                previousWidth,
                                1.0
                            );
                    }
                }

                const double meanConfidence =
                    confidenceSum /
                    std::max<std::size_t>(
                        confidenceCount,
                        1
                    );

                if (meanConfidence < 0.25) {

                    continue;
                }

                ++validTrials;

                const double score =

                    candidate.forwardCoverage +

                    meanConfidence -

                    2.0 * widthPenalty -

                    0.025 * std::abs(offset);

                if (score <= bestScore) {

                    continue;
                }

                bestScore = score;
                bestOffset = offset;

                best = std::move(candidate);

                improved = true;
            }

            // Never replace a valid corridor
            // with a weaker result.

            if (!improved) {

                break;
            }

            corrections.emplace_back(

                retrySection,

                bestOffset * kPi / 180.0
            );

            output = std::move(best);

            ++accepted;

            lastOffset = bestOffset;
        }

        output.headingTrials = trials;

        output.headingValidTrials =
            validTrials;

        output.headingRecoveryRounds =
            rounds;

        output.headingAcceptedCorrections =
            accepted;

        output.headingRecovered =
            accepted > 0;

        output.headingOffsetDeg =
            lastOffset;

        output.headingBaselineCoverage =
            baselineCoverage;

        output.headingCoverageGain =
            output.forwardCoverage -
            baselineCoverage;

        output.headingSearchTimeMs =
            std::chrono::duration<
                double, std::milli
            >(
                Clock::now() -
                recoveryStart
            ).count();

        output.processingTimeMs =
            std::chrono::duration<
                double, std::milli
            >(
                Clock::now() - start
            ).count();

        return output.valid;
    }

private:

    bool estimateSingle(
        const PointCloud& cloud,
        const GroundStatistics& ground,
        CurvedCorridorResult& output,

        const std::vector<ProjectedCurvedBoundary>&
            historical,

        bool adaptiveSearch,

        const std::vector<
            std::pair<int, double>
        >& corrections)
    {
        using Clock = std::chrono::steady_clock;

        const auto start = Clock::now();

        output.sections.clear();
        output.mesh.vertices.clear();
        output.mesh.indices.clear();

        output.mesh.statistics =
            GroundSurfaceStatistics{};

        output.forwardCoverage = 0.0;
        output.minWidth = 0.0;
        output.maxWidth = 0.0;
        output.maxCurvature = 0.0;
        output.processingTimeMs = 0.0;
        output.candidatePoints = 0;
        output.valid = false;

        output.observations.clear();

        output.historicalPoints =
            historical.size();

        output.recoveredLeft = 0;
        output.recoveredRight = 0;
        output.expandedSearches = 0;

        output.stopReason = "INVALID_GROUND";

        const auto finish = [&]()
        {
            output.processingTimeMs =
                std::chrono::duration<
                    double, std::milli
                >(Clock::now() - start).count();

            return output.valid;
        };

        if (!ground.groundDetected ||
            !std::isfinite(ground.planeA) ||
            !std::isfinite(ground.planeB) ||
            !std::isfinite(ground.planeC) ||
            !std::isfinite(ground.planeD) ||
            std::abs(ground.planeC) < 1e-6) {

            return finish();
        }

        // ======================================
        // Stage 1: Extract boundary candidates
        // ======================================

        candidates_.clear();

        candidates_.reserve(cloud.size());

        for (const auto& point : cloud) {

            if (!std::isfinite(point.x) ||
                !std::isfinite(point.y) ||
                !std::isfinite(point.z)) {

                continue;
            }

            const double z = planeHeight(
                point.x,
                point.y,
                ground
            );

            const double height =
                point.z - z;

            if (height < 0.15 ||
                height > 2.0) {

                continue;
            }

            candidates_.push_back({
                point.x,
                point.y
            });
        }

        output.candidatePoints =
            candidates_.size();

        if (candidates_.empty()) {

            output.stopReason = "NO_CANDIDATES";

            return finish();
        }

        output.stopReason = "SECTION_LIMIT";

        // ======================================
        // Stage 2: Start near the vehicle
        // ======================================

        double centerX = 0.0;
        double centerY = 0.0;

        double heading = 0.0;

        double previousWidth = 0.0;

        double accumulatedDistance = 0.0;

        output.sections.reserve(kMaxSections);

        // ======================================
        // Stage 3: Follow the curved corridor
        // ======================================

        for (int sectionIndex = 0;
             sectionIndex < kMaxSections;
             ++sectionIndex) {

            const auto correction =
                std::find_if(

                    corrections.begin(),
                    corrections.end(),

                    [&](const auto& item) {

                        return item.first ==
                            sectionIndex;
                    }
                );

            const bool retrying =
                correction != corrections.end();

            const double headingOffset =
                retrying
                    ? correction->second
                    : 0.0;

            if (retrying) {

                heading = normalizeAngle(
                    heading + headingOffset
                );

                if (!output.sections.empty()) {

                    const auto& previous =
                        output.sections.back();

                    centerX =
                        previous.centerX +
                        kStep * std::cos(heading);

                    centerY =
                        previous.centerY +
                        kStep * std::sin(heading);
                }
            }

            const double tx = std::cos(heading);
            const double ty = std::sin(heading);

            const double nx = -ty;
            const double ny = tx;

            const auto collectSamples =
                [&](double longitudinalWindow)
            {
                leftSamples_.clear();
                rightSamples_.clear();

            for (const auto& candidate :
                 candidates_) {

                const double dx =
                    candidate.x - centerX;

                const double dy =
                    candidate.y - centerY;

                const double longitudinal =
                    dx * tx + dy * ty;

                const double lateral =
                    dx * nx + dy * ny;

                // Cross-section follows the
                // estimated local road tangent.

                if (std::abs(longitudinal) > longitudinalWindow ||
                    std::abs(lateral) > kMaxLateral) {

                    continue;
                }

                if (previousWidth > 0.0) {

                    const double expected =
                        previousWidth * 0.5;

                    const double gate =
                        std::max(
                            1.0,
                            expected * 0.25
                        );

                    if (std::abs(
                            std::abs(lateral) -
                            expected
                        ) > gate) {

                        continue;
                    }
                }

                if (lateral > 2.0) {

                    leftSamples_.push_back(
                        lateral
                    );

                } else if (lateral < -2.0) {

                    rightSamples_.push_back(
                        lateral
                    );
                }
            }

            };

            collectSamples(1.0);

            double leftOffset = 0.0;
            double rightOffset = 0.0;

            float leftConfidence = 0.0f;
            float rightConfidence = 0.0f;

            bool leftValid =
                estimateBoundary(
                    leftSamples_,
                    leftOffset,
                    leftConfidence
                );

            bool rightValid =
                estimateBoundary(
                    rightSamples_,
                    rightOffset,
                    rightConfidence
                );

            // Do not extend beyond available
            // supporting boundary measurements.

            // F1_CURVED_TEMPORAL_FUSION

            if (adaptiveSearch &&
                (!leftValid || !rightValid)) {

                ++output.expandedSearches;

                collectSamples(1.5);

                if (!leftValid) {

                    leftValid =
                        estimateBoundary(
                            leftSamples_,
                            leftOffset,
                            leftConfidence
                        );
                }

                if (!rightValid) {

                    rightValid =
                        estimateBoundary(
                            rightSamples_,
                            rightOffset,
                            rightConfidence
                        );
                }
            }

            const bool leftObserved = leftValid;
            const bool rightObserved = rightValid;

            if (!leftValid) {

                leftValid = recoverBoundary(
                    historical,
                    true,
                    centerX,
                    centerY,
                    tx, ty, nx, ny,
                    previousWidth,
                    leftOffset,
                    leftConfidence
                );
            }

            if (!rightValid) {

                rightValid = recoverBoundary(
                    historical,
                    false,
                    centerX,
                    centerY,
                    tx, ty, nx, ny,
                    previousWidth,
                    rightOffset,
                    rightConfidence
                );
            }

            if (!leftValid || !rightValid) {

                output.stopReason =
                    !leftValid && !rightValid
                        ? "BOTH_BOUNDARIES_MISSING"
                        : !leftValid
                            ? "LEFT_BOUNDARY_MISSING"
                            : "RIGHT_BOUNDARY_MISSING";

                break;
            }

            // Do not accept a completely historical
            // section without current evidence.

            if (!leftObserved &&
                !rightObserved) {

                output.stopReason =
                    "NO_CURRENT_BOUNDARY_SUPPORT";

                break;
            }

            const double width =
                leftOffset - rightOffset;

            if (!std::isfinite(width) ||
                width < kMinWidth ||
                width > kMaxWidth) {

                output.stopReason = "INVALID_WIDTH";

                break;
            }

            if (previousWidth > 0.0) {

                const double widthError =
                    std::abs(
                        width - previousWidth
                    ) / previousWidth;

                if (widthError >
                    kWidthTolerance) {

                    output.stopReason = "WIDTH_CHANGE";

                    break;
                }
            }

            CurvedBoundarySection section;

            section.leftX =
                centerX + nx * leftOffset;

            section.leftY =
                centerY + ny * leftOffset;

            section.rightX =
                centerX + nx * rightOffset;

            section.rightY =
                centerY + ny * rightOffset;

            section.centerX =
                (section.leftX +
                 section.rightX) * 0.5;

            section.centerY =
                (section.leftY +
                 section.rightY) * 0.5;

            section.width = width;

            section.leftObserved = leftObserved;
            section.rightObserved = rightObserved;

            section.leftConfidence = leftConfidence;
            section.rightConfidence = rightConfidence;

            section.heading = heading;

            section.confidence =
                std::min(
                    leftConfidence,
                    rightConfidence
                );

            // ==================================
            // Stage 4: Estimate local direction
            // ==================================

            if (!output.sections.empty()) {

                const auto& previous =
                    output.sections.back();

                const double dx =
                    section.centerX -
                    previous.centerX;

                const double dy =
                    section.centerY -
                    previous.centerY;

                const double distance =
                    std::hypot(dx, dy);

                if (distance < 0.5 ||
                    distance > 3.5) {

                    output.stopReason = "SECTION_DISTANCE";

                    break;
                }

                const double measuredHeading =
                    std::atan2(dy, dx);

                const double headingError =
                    normalizeAngle(
                        measuredHeading -
                        heading
                    );

                if (std::abs(headingError) >
                    kMaxHeadingChange) {

                    output.stopReason = "HEADING_CHANGE";

                    break;
                }

                // Recovery hypotheses may change
                // the predicted search direction.
                // Still constrain the resulting
                // centreline direction relative
                // to the last accepted section.

                if (retrying) {

                    constexpr double
                        maxRecoveryTurn =
                            35.0 * kPi / 180.0;

                    const double turn =
                        std::abs(
                            normalizeAngle(

                                measuredHeading -
                                previous.heading
                            )
                        );

                    if (turn > maxRecoveryTurn) {

                        output.stopReason =
                            "RECOVERY_TURN_LIMIT";

                        break;
                    }
                }

                // Blend heading rather than
                // allowing abrupt direction changes.

                section.heading =
                    normalizeAngle(
                        heading +
                        0.65 * headingError
                    );

                const double curvature =
                    std::abs(
                        normalizeAngle(
                            section.heading -
                            previous.heading
                        )
                    ) / distance;

                output.maxCurvature =
                    std::max(
                        output.maxCurvature,
                        curvature
                    );

                accumulatedDistance += distance;

                if (accumulatedDistance > 60.0) {

                    output.stopReason = "DISTANCE_LIMIT";

                    break;
                }
            }

            section.s = accumulatedDistance;

            if (output.sections.empty()) {

                output.minWidth = width;
                output.maxWidth = width;

            } else {

                output.minWidth =
                    std::min(
                        output.minWidth,
                        width
                    );

                output.maxWidth =
                    std::max(
                        output.maxWidth,
                        width
                    );
            }

            output.sections.push_back(
                section
            );

            previousWidth = width;

            heading = section.heading;

            // Predict the next search centre
            // along the updated local direction.

            centerX =
                section.centerX +
                kStep * std::cos(heading);

            centerY =
                section.centerY +
                kStep * std::sin(heading);
        }

        // ======================================
        // Stage 5: Build the solid corridor mesh
        // ======================================

        if (output.sections.size() < 2) {

            return finish();
        }

        auto& mesh = output.mesh;

        mesh.vertices.reserve(
            output.sections.size() * 2
        );

        mesh.indices.reserve(
            (output.sections.size() - 1) * 6
        );

        for (const auto& section :
             output.sections) {

            const double nx =
                (section.leftX -
                 section.rightX) /
                section.width;

            const double ny =
                (section.leftY -
                 section.rightY) /
                section.width;

            const double lx =
                section.leftX -
                nx * kSafetyMargin;

            const double ly =
                section.leftY -
                ny * kSafetyMargin;

            const double rx =
                section.rightX +
                nx * kSafetyMargin;

            const double ry =
                section.rightY +
                ny * kSafetyMargin;

            mesh.vertices.push_back({

                static_cast<float>(lx),
                static_cast<float>(ly),

                static_cast<float>(
                    planeHeight(lx, ly, ground)
                ),

                section.confidence
            });

            mesh.vertices.push_back({

                static_cast<float>(rx),
                static_cast<float>(ry),

                static_cast<float>(
                    planeHeight(rx, ry, ground)
                ),

                section.confidence
            });
        }

        // ======================================
        // Stage 6: Validate triangle orientation
        // ======================================

        for (std::size_t i = 0;
             i + 1 < output.sections.size();
             ++i) {

            const auto base =
                static_cast<std::uint32_t>(
                    i * 2
                );

            const auto& a = mesh.vertices[base];
            const auto& b = mesh.vertices[base + 1];
            const auto& c = mesh.vertices[base + 2];
            const auto& d = mesh.vertices[base + 3];

            // Reject folded or reversed triangles.

            if (signedArea(a, b, c) <= 1e-6 ||
                signedArea(b, d, c) <= 1e-6) {

                mesh.vertices.resize(
                    (i + 1) * 2
                );

                output.sections.resize(i + 1);

                output.stopReason = "FOLDED_MESH";

                break;
            }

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

        for (const auto& section :
             output.sections) {

            if (section.leftObserved) {

                output.observations.push_back({

                    section.leftX,
                    section.leftY,

                    planeHeight(
                        section.leftX,
                        section.leftY,
                        ground
                    ),

                    section.leftConfidence,
                    true
                });

            } else {

                ++output.recoveredLeft;
            }

            if (section.rightObserved) {

                output.observations.push_back({

                    section.rightX,
                    section.rightY,

                    planeHeight(
                        section.rightX,
                        section.rightY,
                        ground
                    ),

                    section.rightConfidence,
                    false
                });

            } else {

                ++output.recoveredRight;
            }
        }

        // Recalculate statistics after mesh
        // truncation using accepted sections only.

        output.minWidth =
            std::numeric_limits<double>::max();

        output.maxWidth = 0.0;
        output.maxCurvature = 0.0;

        for (std::size_t i = 0;
             i < output.sections.size(); ++i) {

            const auto& section =
                output.sections[i];

            output.minWidth =
                std::min(
                    output.minWidth,
                    section.width
                );

            output.maxWidth =
                std::max(
                    output.maxWidth,
                    section.width
                );

            if (i > 0) {

                const auto& previous =
                    output.sections[i - 1];

                const double ds =
                    section.s - previous.s;

                if (ds > 1e-6) {

                    output.maxCurvature =
                        std::max(

                            output.maxCurvature,

                            std::abs(
                                normalizeAngle(

                                    section.heading -
                                    previous.heading
                                )
                            ) / ds
                        );
                }
            }
        }

        output.forwardCoverage =
            output.sections.back().s;

        output.valid =
            !mesh.indices.empty() &&
            output.forwardCoverage > 0.0;

        mesh.statistics.vertices =
            mesh.vertices.size();

        mesh.statistics.triangles =
            mesh.indices.size() / 3;

        mesh.statistics.valid =
            output.valid;

        return finish();
    }

private:

    static bool recoverBoundary(

        const std::vector<ProjectedCurvedBoundary>&
            history,

        bool left,

        double cx,
        double cy,

        double tx,
        double ty,

        double nx,
        double ny,

        double previousWidth,

        double& offset,
        float& confidence)
    {
        // Require an established corridor width.

        if (previousWidth <= 0.0) {

            return false;
        }

        struct Match {

            double lateral;
            float weight;
            std::size_t frameId;
        };

        std::vector<Match> matches;

        const double expected =
            previousWidth * 0.5 *
            (left ? 1.0 : -1.0);

        const double gate =
            std::max(
                1.0,
                previousWidth * 0.125
            );

        for (const auto& point : history) {

            if (point.left != left ||
                point.age <= 0.0 ||
                point.age > 0.25 ||
                point.confidence < 0.15f) {

                continue;
            }

            const double dx = point.x - cx;
            const double dy = point.y - cy;

            const double longitudinal =
                dx * tx + dy * ty;

            const double lateral =
                dx * nx + dy * ny;

            if (std::abs(longitudinal) > 1.5 ||
                std::abs(lateral - expected) > gate) {

                continue;
            }

            if ((left && lateral <= 2.0) ||
                (!left && lateral >= -2.0)) {

                continue;
            }

            matches.push_back({

                lateral,

                static_cast<float>(
                    point.confidence *
                    std::exp(
                        -std::abs(longitudinal)
                    )
                ),

                point.frameId
            });
        }

        if (matches.size() < 2) {

            return false;
        }

        const auto strongest =
            std::max_element(

                matches.begin(),
                matches.end(),

                [](const Match& a,
                   const Match& b) {

                    return a.weight < b.weight;
                }
            );

        const double reference =
            strongest->lateral;

        double weightedSum = 0.0;
        double weightSum = 0.0;

        std::vector<std::size_t> frames;

        for (const auto& match : matches) {

            if (std::abs(
                    match.lateral - reference
                ) > 0.75) {

                continue;
            }

            // Count each historical scan only once.

            if (std::find(
                    frames.begin(),
                    frames.end(),
                    match.frameId
                ) != frames.end()) {

                continue;
            }

            frames.push_back(match.frameId);

            weightedSum +=
                match.lateral * match.weight;

            weightSum += match.weight;
        }

        if (frames.size() < 2 ||
            weightSum <= 1e-6) {

            return false;
        }

        offset = weightedSum / weightSum;

        confidence = std::min(

            0.55f,

            static_cast<float>(
                weightSum /
                frames.size()
            )
        );

        return std::isfinite(offset);
    }

    struct Candidate
    {
        double x;
        double y;
    };

    std::vector<Candidate> candidates_;

    std::vector<double> leftSamples_;
    std::vector<double> rightSamples_;

    static double normalizeAngle(double angle)
    {
        return std::remainder(
            angle,
            2.0 * kPi
        );
    }

    static double planeHeight(
        double x,
        double y,
        const GroundStatistics& ground)
    {
        return -(
            ground.planeA * x +
            ground.planeB * y +
            ground.planeD
        ) / ground.planeC;
    }

    static bool estimateBoundary(
        std::vector<double>& samples,
        double& offset,
        float& confidence)
    {
        if (samples.size() < 3) {

            return false;
        }

        std::sort(
            samples.begin(),
            samples.end(),

            [](double a, double b) {

                return std::abs(a) <
                       std::abs(b);
            }
        );

        constexpr double tolerance = 0.6;

        for (std::size_t i = 0;
             i < samples.size();
             ++i) {

            std::size_t end = i + 1;

            while (end < samples.size() &&

                   std::abs(
                       samples[end] -
                       samples[i]
                   ) <= tolerance) {

                ++end;
            }

            const auto count = end - i;

            if (count < 3) {

                continue;
            }

            offset =
                samples[i + count / 2];

            confidence =
                std::min(
                    1.0f,
                    static_cast<float>(count) /
                        10.0f
                );

            return true;
        }

        return false;
    }

    template<typename Vertex>
    static double signedArea(
        const Vertex& a,
        const Vertex& b,
        const Vertex& c)
    {
        return
            (b.x - a.x) * (c.y - a.y) -
            (b.y - a.y) * (c.x - a.x);
    }
};
