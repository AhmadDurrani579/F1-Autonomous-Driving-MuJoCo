#pragma once
#include "Phase68Config.h"
#include "../models/BrakingDistanceModel.h"
#include <cmath>
#include <algorithm>
#include <cstdlib>

namespace f1 {
// Experimental Monza simulation cruise envelope, not a guarantee of unseen
// obstacles. Local trajectory selection retains its validated <=15 m/s cap.
class AdaptiveCruisePolicy {
public:
    static bool enabled() noexcept {
        const auto* s=std::getenv("F1_ADAPTIVE_CRUISE");
        return Phase68Config::enabled() && s && std::strcmp(s,"1")==0;
    }
    static constexpr double avoidanceMaximum=15.0;
    static double requiredRange(double speed,double passCap=15.0) noexcept {
        if(!std::isfinite(speed)||!std::isfinite(passCap)||speed<0||passCap<5||passCap>15)
            return INFINITY;
        if(speed<=passCap)return 0;
        const BrakingDistanceConfig c{};
        const auto emergency=BrakingDistanceModel::estimate(speed,BrakingMode::Emergency,c);
        const auto normal=BrakingDistanceModel::estimate(passCap,BrakingMode::Normal,c);
        if(!emergency.valid||!normal.valid)return INFINITY;
        const double brakeSpeed=speed+c.maximumApproachAcceleration*c.reactionTime;
        const double transition=(brakeSpeed*brakeSpeed-passCap*passCap)/(2*c.emergencyDeceleration);
        // Leave time for low-speed trajectory admission, and preserve an
        // independent full-stop reserve. The measured -500Nm rear command
        // supports the conservative emergency deceleration on straight roads.
        // The unchanged local query starts at 100m. Reach the avoidance
        // cap before that query can latch its normal-braking policy.
        const double reserve=std::max(105.0,normal.requiredDistance+10.0);
        return std::max(emergency.requiredDistance+5.0,
            emergency.reactionDistance+transition+reserve);
    }
    static double limit(double requested,double passCap,double observed,double straight) noexcept {
        if(!std::isfinite(requested)||requested<0||!std::isfinite(passCap)||passCap<5||passCap>15)return 0;
        const double lo=std::min(requested,passCap);
        if(requested<=passCap||!std::isfinite(observed)||!std::isfinite(straight)||observed<0||straight<0)return lo;
        const double range=std::min(observed,straight);
        double a=passCap,b=std::min(requested,40.0);
        for(int i=0;i<32;++i){
            const double m=(a+b)/2;
            if(requiredRange(m,passCap)<=range)a=m;else b=m;
        }
        return a;
    }
};
}
