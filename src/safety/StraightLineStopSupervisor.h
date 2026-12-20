#pragma once

#include "PredictiveBrakingPolicy.h"

#include <algorithm>
#include <cmath>

namespace f1 {

struct StraightLineStopResult {

    BrakingPolicyResult policy{};

    double nominalTorque = 0.0;

    double requestedTorque = 0.0;

    bool latched = false;

    bool emergency = false;

    bool stopped = false;

    bool transitioned = false;
};

class StraightLineStopSupervisor {

public:

    bool latched() const noexcept {
        return latched_;
    }

    void reset() noexcept {

        latched_ = false;

        emergency_ = false;

        stopped_ = false;
    }

    StraightLineStopResult update(

        double longitudinalSpeed,

        double nominalTorque,

        const ForwardHazardResult& forward,

        bool persistentCollision,

        double simulationTime

    ) noexcept {

        StraightLineStopResult result{};

        result.nominalTorque = nominalTorque;

        result.requestedTorque =

            std::isfinite(nominalTorque)
                ? nominalTorque
                : 0.0;

        const bool previousLatch = latched_;

        const bool previousEmergency = emergency_;

        const bool previousStopped = stopped_;

        // Observable free-space integration is not yet
        // enabled for this straight-line experiment.

        const ObservedFreeDistance visibility{};

        result.policy =

            PredictiveBrakingPolicy::evaluate(

                longitudinalSpeed,

                forward,

                visibility,

                persistentCollision,

                simulationTime
            );

        if (

            persistentCollision ||

            result.policy.status ==
                BrakingPolicyStatus::EmergencyBraking

        ) {

            latched_ = true;

            emergency_ = true;

        } else if (

            result.policy.status ==
                BrakingPolicyStatus::NormalBraking

        ) {

            latched_ = true;
        }

        // Retain braking even if perception disappears
        // or the Dynamic MPC controller disengages.

        if (latched_) {

            const double maximumTorque =

                emergency_ ? 500.0 : 280.0;

            if (std::isfinite(longitudinalSpeed)) {

                const double fraction =

                    std::clamp(

                        longitudinalSpeed / 0.5,

                        0.0,

                        1.0
                    );

                // Matches the validated physical
                // proportional stop-and-hold profile.

                result.requestedTorque =

                    -maximumTorque * fraction;

                stopped_ =

                    std::abs(longitudinalSpeed) <= 0.01;

            } else {

                result.requestedTorque = 0.0;

                stopped_ = false;
            }
        }

        result.latched = latched_;

        result.emergency = emergency_;

        result.stopped = stopped_;

        result.transitioned =

            previousLatch != latched_ ||

            previousEmergency != emergency_ ||

            previousStopped != stopped_;

        return result;
    }

private:

    bool latched_ = false;

    bool emergency_ = false;

    bool stopped_ = false;
};

}  // namespace f1
