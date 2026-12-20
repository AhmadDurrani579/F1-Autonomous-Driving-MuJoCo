#pragma once

#include "ConvexPolygonCollision.h"

#include <array>
#include <cmath>
#include <cstddef>
#include <algorithm>

namespace f1 {

struct PolygonClipResult {

    static constexpr std::size_t kMaxVertices = 16;

    std::array<
        FootprintPoint,
        kMaxVertices
    > vertices{};

    std::size_t vertexCount = 0;

    double area = 0.0;

    bool valid = false;
};

class ConvexPolygonClipper {

private:

    static double cross(

        const FootprintPoint& a,
        const FootprintPoint& b,
        const FootprintPoint& p

    ) noexcept {

        return

            (b.x - a.x) * (p.y - a.y) -

            (b.y - a.y) * (p.x - a.x);
    }

public:

    template<std::size_t N>
    static double polygonArea(

        const std::array<FootprintPoint, N>& polygon,

        std::size_t count

    ) noexcept {

        if (count < 3 || count > N) {
            return 0.0;
        }

        double area = 0.0;

        for (std::size_t i = 1;
             i + 1 < count;
             ++i) {

            area += cross(

                polygon[0],

                polygon[i],

                polygon[i + 1]
            );
        }

        return std::abs(area) * 0.5;
    }

    template<std::size_t N>
    static PolygonClipResult clipTriangle(

        const std::array<FootprintPoint, N>& polygon,

        std::size_t count,

        const std::array<FootprintPoint, 3>& triangle

    ) noexcept {

        PolygonClipResult result{};

        if (

            count < 3 ||

            count > N ||

            count > 8 ||

            !ConvexPolygonCollision::check(

                polygon, count,

                polygon, count

            ).isValid() ||

            !ConvexPolygonCollision::check(

                triangle, 3,

                triangle, 3

            ).isValid()

        ) {

            return result;
        }

        const double orientation = cross(

            triangle[0],

            triangle[1],

            triangle[2]
        );

        const double winding =
            orientation > 0.0 ? 1.0 : -1.0;

        std::array<
            FootprintPoint,
            PolygonClipResult::kMaxVertices
        > input{}, output{};

        std::copy_n(

            polygon.begin(),

            count,

            input.begin()
        );

        std::size_t inputCount = count;

        // Clip the subject polygon against
        // each of the triangle's three edges.

        for (std::size_t edge = 0;
             edge < 3;
             ++edge) {

            if (inputCount == 0) {

                result.valid = true;

                return result;
            }

            const auto& a = triangle[edge];

            const auto& b =
                triangle[(edge + 1) % 3];

            std::size_t outputCount = 0;

            auto append = [&](

                const FootprintPoint& point

            ) noexcept {

                if (

                    outputCount >= output.size() ||

                    !std::isfinite(point.x) ||

                    !std::isfinite(point.y)

                ) {

                    return false;
                }

                output[outputCount++] = point;

                return true;
            };

            auto previous =
                input[inputCount - 1];

            double previousSide =
                winding * cross(a, b, previous);

            if (!std::isfinite(previousSide)) {
                return result;
            }

            for (std::size_t i = 0;
                 i < inputCount;
                 ++i) {

                const auto current = input[i];

                const double currentSide =

                    winding *
                    cross(a, b, current);

                if (!std::isfinite(currentSide)) {
                    return result;
                }

                const bool previousInside =
                    previousSide >= 0.0;

                const bool currentInside =
                    currentSide >= 0.0;

                if (previousInside != currentInside) {

                    const double denominator =

                        previousSide - currentSide;

                    if (

                        !std::isfinite(denominator) ||

                        denominator == 0.0

                    ) {

                        return result;
                    }

                    const double t = std::clamp(

                        previousSide / denominator,

                        0.0,

                        1.0
                    );

                    FootprintPoint intersection{

                        previous.x +

                        t * (current.x - previous.x),

                        previous.y +

                        t * (current.y - previous.y)
                    };

                    if (!append(intersection)) {

                        return result;
                    }
                }

                if (currentInside) {

                    if (!append(current)) {

                        return result;
                    }
                }

                previous = current;

                previousSide = currentSide;
            }

            input = output;

            inputCount = outputCount;
        }

        result.vertices = input;

        result.vertexCount = inputCount;

        result.area = polygonArea(

            input,

            inputCount
        );

        result.valid = std::isfinite(result.area);

        return result;
    }
};

}  // namespace f1
