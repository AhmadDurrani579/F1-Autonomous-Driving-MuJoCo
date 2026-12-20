#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>

enum class LiDARRayStatus : std::uint8_t {

    Unknown = 0,

    ValidHit,

    NoHit,

    BelowMinimumRange,

    Invalid
};

class LiDARRayClassifier {

public:

    static LiDARRayStatus classify(

        double distance,

        int geometryId,

        std::size_t geometryCount,

        double minimumRange,

        double maximumRange

    ) noexcept {

        if (!std::isfinite(minimumRange) ||

            !std::isfinite(maximumRange) ||

            minimumRange < 0.0 ||

            maximumRange <= minimumRange ||

            !std::isfinite(distance)) {

            return LiDARRayStatus::Invalid;
        }

        // MuJoCo no-hit sentinel pair.

        if (distance == -1.0 && geometryId == -1) {

            return LiDARRayStatus::NoHit;
        }

        if (distance < 0.0 ||

            geometryId < 0 ||

            static_cast<std::size_t>(geometryId) >=
                geometryCount ||

            distance > maximumRange) {

            return LiDARRayStatus::Invalid;
        }

        if (distance < minimumRange) {

            return LiDARRayStatus::BelowMinimumRange;
        }

        return LiDARRayStatus::ValidHit;
    }

    static const char* statusName(

        LiDARRayStatus status

    ) noexcept {

        switch (status) {

            case LiDARRayStatus::ValidHit:
                return "VALID_HIT";

            case LiDARRayStatus::NoHit:
                return "NO_HIT";

            case LiDARRayStatus::BelowMinimumRange:
                return "BELOW_MINIMUM_RANGE";

            case LiDARRayStatus::Invalid:
                return "INVALID";

            default:
                return "UNKNOWN";
        }
    }
};

static_assert(
    sizeof(LiDARRayStatus) == 1,
    "Ray status must occupy one byte"
);
