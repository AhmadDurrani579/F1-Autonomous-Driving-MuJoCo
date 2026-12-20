#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace f1 {

enum class AvoidancePathStatus {

    InvalidInput,

    SteeringLimitExceeded,

    CapacityExceeded,

    Generated
};

struct AvoidancePathPoint {

    double x = 0.0;
    double y = 0.0;

    double heading = 0.0;

    double curvature = 0.0;

    double steering = 0.0;

    double forwardProgress = 0.0;

    double lateralOffset = 0.0;

    double arcLength = 0.0;
};

struct AvoidancePathRequest {

    double x = 0.0;
    double y = 0.0;

    double heading = 0.0;

    // Positive offset = left.
    // Negative offset = right.

    double lateralOffset = 3.0;

    double entryLength = 13.0;

    double passingLength = 8.0;

    double returnLength = 13.0;

    double wheelbase = 3.6;

    double steeringLimit = 0.4;

    double sampleSpacing = 0.25;

    double approachLength = 0.0;

    bool isValid() const noexcept {

        return

            std::isfinite(x) &&
            std::isfinite(y) &&
            std::isfinite(heading) &&

            std::isfinite(lateralOffset) &&

            std::isfinite(approachLength) &&
            approachLength >= 0.0 &&
            std::isfinite(entryLength) &&
            std::isfinite(passingLength) &&
            std::isfinite(returnLength) &&

            std::isfinite(wheelbase) &&
            std::isfinite(steeringLimit) &&
            std::isfinite(sampleSpacing) &&

            std::abs(lateralOffset) > 1e-9 &&

            entryLength > 0.0 &&

            passingLength >= 0.0 &&

            returnLength > 0.0 &&

            wheelbase > 0.0 &&

            steeringLimit > 0.0 &&

            steeringLimit < 1.5707963267948966 &&

            sampleSpacing > 0.0;
    }
};

struct LocalAvoidanceTrajectory {

    static constexpr std::size_t kMaxPoints = 257;

    std::array<
        AvoidancePathPoint,
        kMaxPoints
    > points{};

    AvoidancePathStatus status =
        AvoidancePathStatus::InvalidInput;

    std::size_t pointCount = 0;

    double pathLength = 0.0;
    double targetSpeed = 5.0;

    double conservativeSteeringBound = 0.0;

    double maximumSampledSteering = 0.0;

    bool valid = false;
};

class LocalAvoidanceTrajectoryGenerator {

private:

    struct Transition {

        double offset = 0.0;

        double firstDerivative = 0.0;

        double secondDerivative = 0.0;
    };

    static Transition quintic(

        double startOffset,

        double endOffset,

        double length,

        double progress

    ) noexcept {

        const double u =

            std::clamp(progress / length, 0.0, 1.0);

        const double u2 = u * u;

        const double u3 = u2 * u;

        const double u4 = u3 * u;

        const double u5 = u4 * u;

        const double displacement =

            endOffset - startOffset;

        Transition result{};

        result.offset =

            startOffset +

            displacement *
            (10.0 * u3 - 15.0 * u4 + 6.0 * u5);

        result.firstDerivative =

            displacement *

            (30.0 * u2 - 60.0 * u3 + 30.0 * u4)

            / length;

        result.secondDerivative =

            displacement *

            (60.0 * u - 180.0 * u2 + 120.0 * u3)

            / (length * length);

        return result;
    }

public:

    static LocalAvoidanceTrajectory generate(

        const AvoidancePathRequest& request

    ) noexcept {

        LocalAvoidanceTrajectory result{};

        if (!request.isValid()) {

            return result;
        }

        // Analytical upper bound of the absolute
        // second derivative of the quintic transition.

        constexpr double quinticSecondDerivativeBound =

            5.773502691896258;

        const double minimumTransitionLength =

            std::min(

                request.entryLength,

                request.returnLength
            );

        const double curvatureBound =

            quinticSecondDerivativeBound *

            std::abs(request.lateralOffset) /

            (
                minimumTransitionLength *
                minimumTransitionLength
            );

        result.conservativeSteeringBound =

            std::atan(

                request.wheelbase * curvatureBound
            );

        if (!std::isfinite(curvatureBound) ||

            result.conservativeSteeringBound >

                request.steeringLimit) {

            result.status =

                AvoidancePathStatus::SteeringLimitExceeded;

            return result;
        }

        const double approachSteps = std::ceil(request.approachLength / request.sampleSpacing);

        const double entrySteps =

            std::ceil(

                request.entryLength /

                request.sampleSpacing
            );

        const double passingSteps =

            std::ceil(

                request.passingLength /

                request.sampleSpacing
            );

        const double returnSteps =

            std::ceil(

                request.returnLength /

                request.sampleSpacing
            );

        const double totalPoints =

            1.0 + approachSteps + entrySteps + passingSteps + returnSteps;

        if (!std::isfinite(totalPoints) ||

            totalPoints >

                LocalAvoidanceTrajectory::kMaxPoints) {

            result.status =

                AvoidancePathStatus::CapacityExceeded;

            return result;
        }

        const double c = std::cos(request.heading);

        const double s = std::sin(request.heading);

        auto append = [&](

            double progress,

            const Transition& transition

        ) noexcept {

            AvoidancePathPoint point{};

            point.x =

                request.x +

                c * progress -

                s * transition.offset;

            point.y =

                request.y +

                s * progress +

                c * transition.offset;

            point.heading =

                std::remainder(

                    request.heading +

                    std::atan(transition.firstDerivative),

                    6.28318530717958647692
                );

            const double tangentScale =

                1.0 +

                transition.firstDerivative *
                transition.firstDerivative;

            point.curvature =

                transition.secondDerivative /

                std::pow(tangentScale, 1.5);

            point.steering =

                std::atan(

                    request.wheelbase * point.curvature
                );

            point.forwardProgress = progress;

            point.lateralOffset = transition.offset;

            if (!std::isfinite(point.x) ||

                !std::isfinite(point.y) ||

                !std::isfinite(point.heading) ||

                !std::isfinite(point.curvature) ||

                !std::isfinite(point.steering) ||

                result.pointCount >= result.points.size()) {

                return false;
            }

            if (result.pointCount > 0) {

                const auto& previous =

                    result.points[result.pointCount - 1];

                result.pathLength +=

                    std::hypot(

                        point.x - previous.x,

                        point.y - previous.y
                    );
            }

            if (!std::isfinite(result.pathLength)) {

                return false;
            }

            point.arcLength = result.pathLength;

            result.maximumSampledSteering =

                std::max(

                    result.maximumSampledSteering,

                    std::abs(point.steering)
                );

            result.points[result.pointCount++] = point;

            return true;
        };

        // Straight approach: slow along the racing-line tangent before
        // beginning lateral motion. The complete approach is validated.
        const auto nApproach=static_cast<std::size_t>(approachSteps);
        for(std::size_t i=0;i<nApproach;++i) {
            if(!append(request.approachLength*static_cast<double>(i)/nApproach,
                       Transition{})) return LocalAvoidanceTrajectory{};
        }

        // Stage 1: smooth lateral entry.

        const auto nEntry =

            static_cast<std::size_t>(entrySteps);

        for (std::size_t i = 0; i <= nEntry; ++i) {

            const double progress =

                request.entryLength *

                static_cast<double>(i) /

                static_cast<double>(nEntry);

            if (!append(

                request.approachLength + progress,

                quintic(

                    0.0,

                    request.lateralOffset,

                    request.entryLength,

                    progress
                )

            )) {

                return LocalAvoidanceTrajectory{};
            }
        }

        // Stage 2: travel alongside the obstacle.

        const auto nPassing =

            static_cast<std::size_t>(passingSteps);

        for (std::size_t i = 1; i <= nPassing; ++i) {

            const double progress =

                request.passingLength *

                static_cast<double>(i) /

                static_cast<double>(nPassing);

            Transition constant{};

            constant.offset = request.lateralOffset;

            if (!append(

                request.approachLength + request.entryLength + progress,

                constant

            )) {

                return LocalAvoidanceTrajectory{};
            }
        }

        // Stage 3: return to the original heading line.

        const auto nReturn =

            static_cast<std::size_t>(returnSteps);

        for (std::size_t i = 1; i <= nReturn; ++i) {

            const double progress =

                request.returnLength *

                static_cast<double>(i) /

                static_cast<double>(nReturn);

            if (!append(

                request.approachLength + request.entryLength +

                    request.passingLength + progress,

                quintic(

                    request.lateralOffset,

                    0.0,

                    request.returnLength,

                    progress
                )

            )) {

                return LocalAvoidanceTrajectory{};
            }
        }

        result.valid = true;

        result.status = AvoidancePathStatus::Generated;

        return result;
    }
};

}  // namespace f1
