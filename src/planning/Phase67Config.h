#pragma once
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>

namespace f1 {

// Experimental simulation mode. Phase 66 remains the default.
struct Phase67Config {
    static bool enabled() noexcept {
        const char* s = std::getenv("F1_PHASE67");
        return s && std::strcmp(s, "1") == 0;
    }
    static double speedLimit() noexcept {
        if (!enabled()) return 5.0;
        const char* s = std::getenv("F1_AVOIDANCE_SPEED_LIMIT");
        if (!s) return 5.0;
        char* end = nullptr;
        const double v = std::strtod(s, &end);
        return end != s && *end == '\0' && std::isfinite(v)
            && v >= 5.0 && v <= 15.0 ? v : 5.0;
    }
};
}
