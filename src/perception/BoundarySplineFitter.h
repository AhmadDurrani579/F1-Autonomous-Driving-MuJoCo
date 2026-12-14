#pragma once

#include "SpatialBoundaryTracer.h"

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

struct BoundarySplineSample
{
    double x = 0.0;
    double y = 0.0;

    double s = 0.0;
    double heading = 0.0;

    float confidence = 0.0f;
};

struct BoundarySplineResult
{
    std::vector<BoundarySplineSample> samples;

    std::size_t inputPoints = 0;
    std::size_t controlPoints = 0;

    double length = 0.0;

    double rmsError = 0.0;
    double maxError = 0.0;

    bool valid = false;

    const char* stopReason = "NOT_STARTED";
};

class BoundarySplineFitter
{
public:

    static constexpr int kDegree = 3;

    static constexpr double kControlSpacing = 2.0;

    static constexpr double kSampleSpacing = 0.5;

    static constexpr double kMaxError = 0.75;

    static constexpr double kRegularisation = 0.05;

    bool fit(
        const SpatialBoundaryTrace& trace,
        BoundarySplineResult& result) const
    {
        result = BoundarySplineResult{};

        result.inputPoints =
            trace.points.size();

        if (!trace.valid ||
            trace.points.size() < 4 ||
            !std::isfinite(trace.length) ||
            trace.length < 2.0) {

            result.stopReason = "INVALID_TRACE";

            return false;
        }

        const int n =
            static_cast<int>(
                trace.points.size()
            );

        // ==================================
        // 1. Select control point count
        // ==================================

        const int controls = std::clamp(

            static_cast<int>(
                std::ceil(
                    trace.length /
                    kControlSpacing
                )
            ) + kDegree,

            4,

            n
        );

        result.controlPoints = controls;

        const auto knots =
            createKnots(controls);

        // ==================================
        // 2. Construct weighted fitting system
        // ==================================

        const int regularisationRows =
            controls - 2;

        Eigen::MatrixXd A =
            Eigen::MatrixXd::Zero(

                n + regularisationRows + 2,

                controls
            );

        Eigen::MatrixXd B =
            Eigen::MatrixXd::Zero(

                n + regularisationRows + 2,

                2
            );

        for (int i = 0; i < n; ++i) {

            const auto& point =
                trace.points[i];

            const double u =
                std::clamp(

                    point.s / trace.length,

                    0.0,
                    1.0
                );

            const double weight =
                std::sqrt(

                    std::clamp(
                        static_cast<double>(
                            point.confidence
                        ),
                        0.10,
                        1.0
                    )
                );

            const auto basis =
                evaluateBasis(
                    u,
                    knots,
                    controls
                );

            for (int j = 0;
                 j < controls;
                 ++j) {

                A(i, j) =
                    weight * basis[j];
            }

            B(i, 0) =
                weight * point.x;

            B(i, 1) =
                weight * point.y;
        }

        // ==================================
        // 3. Smooth control point transitions
        // ==================================

        const double lambda =
            std::sqrt(
                kRegularisation
            );

        for (int i = 0;
             i < regularisationRows;
             ++i) {

            const int row = n + i;

            A(row, i) = lambda;

            A(row, i + 1) =
                -2.0 * lambda;

            A(row, i + 2) = lambda;
        }

        // Strongly anchor both endpoints.

        const int firstRow =
            n + regularisationRows;

        const int lastRow =
            firstRow + 1;

        constexpr double endpointWeight =
            10.0;

        A(firstRow, 0) =
            endpointWeight;

        A(lastRow, controls - 1) =
            endpointWeight;

        B(firstRow, 0) =
            endpointWeight *
            trace.points.front().x;

        B(firstRow, 1) =
            endpointWeight *
            trace.points.front().y;

        B(lastRow, 0) =
            endpointWeight *
            trace.points.back().x;

        B(lastRow, 1) =
            endpointWeight *
            trace.points.back().y;

        // ==================================
        // 4. Solve using QR decomposition
        // ==================================

        Eigen::ColPivHouseholderQR<
            Eigen::MatrixXd
        > solver(A);

        if (solver.rank() < controls) {

            result.stopReason =
                "RANK_DEFICIENT";

            return false;
        }

        const Eigen::MatrixXd coefficients =
            solver.solve(B);

        if (!coefficients.allFinite()) {

            result.stopReason =
                "NONFINITE_SOLUTION";

            return false;
        }

        // ==================================
        // 5. Validate against measured points
        // ==================================

        double squaredError = 0.0;

        for (const auto& point :
             trace.points) {

            const double u =
                std::clamp(

                    point.s /
                    trace.length,

                    0.0,
                    1.0
                );

            const auto fitted =
                evaluateCurve(

                    u,
                    knots,
                    coefficients
                );

            const double error =
                std::hypot(

                    fitted.x() - point.x,

                    fitted.y() - point.y
                );

            squaredError +=
                error * error;

            result.maxError =
                std::max(
                    result.maxError,
                    error
                );
        }

        result.rmsError =
            std::sqrt(

                squaredError /
                trace.points.size()
            );

        if (!std::isfinite(
                result.maxError
            ) ||

            result.maxError >
                kMaxError) {

            result.stopReason =
                "FIT_ERROR_LIMIT";

            return false;
        }

        // ==================================
        // 6. Sample the fitted spline
        // ==================================

        const int intervals =
            std::max(

                1,

                static_cast<int>(
                    std::ceil(

                        trace.length /
                        kSampleSpacing
                    )
                )
            );

        result.samples.reserve(
            intervals + 1
        );

        Eigen::Vector2d previous =
            Eigen::Vector2d::Zero();

        for (int i = 0;
             i <= intervals;
             ++i) {

            const double u =
                static_cast<double>(i) /
                intervals;

            const auto position =
                evaluateCurve(

                    u,
                    knots,
                    coefficients
                );

            // Numerical tangent estimation.

            constexpr double epsilon =
                1e-4;

            const auto before =
                evaluateCurve(

                    std::max(
                        0.0,
                        u - epsilon
                    ),

                    knots,
                    coefficients
                );

            const auto after =
                evaluateCurve(

                    std::min(
                        1.0,
                        u + epsilon
                    ),

                    knots,
                    coefficients
                );

            const Eigen::Vector2d tangent =
                after - before;

            if (!position.allFinite() ||
                !tangent.allFinite() ||
                tangent.norm() < 1e-8) {

                result.samples.clear();

                result.stopReason =
                    "INVALID_TANGENT";

                return false;
            }

            // Validate spatial measurement
            // support at every sampled point.

            double nearestDistance =
                std::numeric_limits<
                    double
                >::max();

            float confidence = 0.0f;

            for (const auto& measured :
                 trace.points) {

                const double distance =
                    std::hypot(

                        position.x() -
                            measured.x,

                        position.y() -
                            measured.y
                    );

                if (distance <
                    nearestDistance) {

                    nearestDistance =
                        distance;

                    confidence =
                        measured.confidence;
                }
            }

            if (nearestDistance > 1.5) {

                result.stopReason =
                    "INSUFFICIENT_SUPPORT";

                break;
            }

            BoundarySplineSample sample;

            sample.x = position.x();
            sample.y = position.y();

            if (i > 0) {

                result.length +=

                    (position - previous)
                        .norm();
            }

            sample.s = result.length;

            sample.heading =
                std::atan2(

                    tangent.y(),
                    tangent.x()
                );

            sample.confidence =
                confidence *

                static_cast<float>(

                    std::exp(
                        -nearestDistance
                    )
                );

            result.samples.push_back(
                sample
            );

            previous = position;
        }

        result.valid =

            result.samples.size() >= 4 &&

            result.length >= 2.0;

        if (result.valid &&

            result.samples.size() ==
                static_cast<std::size_t>(
                    intervals + 1
                )) {

            result.stopReason =
                "COMPLETE";
        }

        return result.valid;
    }

private:

    static std::vector<double> createKnots(
        int controls)
    {
        const int count =
            controls + kDegree + 1;

        std::vector<double> knots(
            count,
            0.0
        );

        for (int i = 0;
             i < count;
             ++i) {

            if (i <= kDegree) {

                knots[i] = 0.0;

            } else if (i >= controls) {

                knots[i] = 1.0;

            } else {

                knots[i] =

                    static_cast<double>(
                        i - kDegree
                    ) /

                    (controls - kDegree);
            }
        }

        return knots;
    }

    static std::vector<double> evaluateBasis(

        double u,

        const std::vector<double>& knots,

        int controls)
    {
        std::vector<double> basis(
            knots.size() - 1,
            0.0
        );

        // Handle the clamped endpoint.

        if (u >= 1.0) {

            basis.resize(controls);

            basis.back() = 1.0;

            return basis;
        }

        // Degree-zero basis.

        for (std::size_t i = 0;
             i < basis.size();
             ++i) {

            if (knots[i] <= u &&
                u < knots[i + 1]) {

                basis[i] = 1.0;
            }
        }

        // Cox-de Boor recursion.

        for (int degree = 1;
             degree <= kDegree;
             ++degree) {

            std::vector<double> next(
                basis.size(),
                0.0
            );

            for (std::size_t i = 0;

                 i + degree + 1 <
                     knots.size();

                 ++i) {

                const double aDenominator =

                    knots[i + degree] -
                    knots[i];

                const double bDenominator =

                    knots[i + degree + 1] -
                    knots[i + 1];

                double a = 0.0;
                double b = 0.0;

                if (aDenominator > 1e-12) {

                    a =

                        (u - knots[i]) /

                        aDenominator *

                        basis[i];
                }

                if (bDenominator > 1e-12) {

                    b =

                        (
                            knots[
                                i + degree + 1
                            ] - u
                        ) /

                        bDenominator *

                        basis[i + 1];
                }

                next[i] = a + b;
            }

            basis.swap(next);
        }

        basis.resize(controls);

        return basis;
    }

    static Eigen::Vector2d evaluateCurve(

        double u,

        const std::vector<double>& knots,

        const Eigen::MatrixXd& coefficients)
    {
        const int controls =
            static_cast<int>(
                coefficients.rows()
            );

        const auto basis =
            evaluateBasis(
                u,
                knots,
                controls
            );

        Eigen::Vector2d position =
            Eigen::Vector2d::Zero();

        for (int i = 0;
             i < controls;
             ++i) {

            position.x() +=

                basis[i] *
                coefficients(i, 0);

            position.y() +=

                basis[i] *
                coefficients(i, 1);
        }

        return position;
    }
};
