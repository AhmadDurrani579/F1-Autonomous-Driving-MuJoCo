#pragma once

#include <array>
#include <cmath>

namespace f1 {

struct FootprintPoint {
    double x = 0.0;
    double y = 0.0;
};

struct VehicleFootprintDimensions {

    double front = 2.85;
    double rear = 2.85;
    double left = 1.20;
    double right = 1.20;

    double length() const noexcept {
        return front + rear;
    }

    double width() const noexcept {
        return left + right;
    }

    bool isValid() const noexcept {

        return std::isfinite(front) &&
               std::isfinite(rear) &&
               std::isfinite(left) &&
               std::isfinite(right) &&
               front > 0.0 &&
               rear > 0.0 &&
               left > 0.0 &&
               right > 0.0;
    }
};

struct VehicleFootprint {

    // Counterclockwise corner order:
    // Front-left, rear-left,
    // rear-right, front-right.

    std::array<FootprintPoint, 4> corners{};

    double x = 0.0;
    double y = 0.0;
    double heading = 0.0;
    double time = 0.0;

    bool valid = false;
};

class VehicleFootprintGenerator {

public:

    explicit VehicleFootprintGenerator(
        VehicleFootprintDimensions dimensions = {}
    ) noexcept
        : dimensions_(dimensions) {}

    const VehicleFootprintDimensions&
    dimensions() const noexcept {
        return dimensions_;
    }

    VehicleFootprint generate(
        double x,
        double y,
        double heading,
        double time = 0.0
    ) const noexcept {

        VehicleFootprint result{};

        if (!dimensions_.isValid() ||
            !std::isfinite(x) ||
            !std::isfinite(y) ||
            !std::isfinite(heading) ||
            !std::isfinite(time)) {
            return result;
        }

        const double c = std::cos(heading);
        const double s = std::sin(heading);

        const std::array<FootprintPoint, 4> local{{
            { dimensions_.front, dimensions_.left },
            {-dimensions_.rear,  dimensions_.left },
            {-dimensions_.rear, -dimensions_.right},
            { dimensions_.front,-dimensions_.right}
        }};

        for (std::size_t i = 0; i < local.size(); ++i) {

            const double lx = local[i].x;
            const double ly = local[i].y;

            result.corners[i].x =
                x + c * lx - s * ly;

            result.corners[i].y =
                y + s * lx + c * ly;

            if (!std::isfinite(result.corners[i].x) ||
                !std::isfinite(result.corners[i].y)) {
                return VehicleFootprint{};
            }
        }

        result.x = x;
        result.y = y;
        result.heading = heading;
        result.time = time;
        result.valid = true;

        return result;
    }

private:

    VehicleFootprintDimensions dimensions_;
};

}  // namespace f1
