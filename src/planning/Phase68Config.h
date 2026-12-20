#pragma once
#include "Phase67Config.h"

namespace f1 {
struct Phase68Config {
    static bool enabled() noexcept {
        const char* value = std::getenv("F1_PHASE68");
        return Phase67Config::enabled() && value &&
               std::strcmp(value, "1") == 0;
    }
};
}
