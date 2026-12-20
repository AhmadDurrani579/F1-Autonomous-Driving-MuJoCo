#pragma once
#include "Phase68Config.h"
namespace f1 {
struct Phase69Config {
    static bool shadow() noexcept {
        const char* value=std::getenv("F1_PHASE69_SHADOW");
        return Phase68Config::enabled() && value && std::strcmp(value,"1")==0;
    }
};
}
