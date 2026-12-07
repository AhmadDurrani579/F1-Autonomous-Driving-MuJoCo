#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

#include "SensorTypes.h"
#include "VehicleGeometry.h"


struct WheelDiagnosticData {

    double referenceVelocity =
        std::numeric_limits<double>::quiet_NaN();

    double velocityError =
        std::numeric_limits<double>::quiet_NaN();

    double slipRatio =
        std::numeric_limits<double>::quiet_NaN();

    bool referenceValid = false;

    bool slipValid = false;
};


struct WheelEncoderDiagnosticsData {

    double timestamp = 0.0;

    std::uint64_t sequence = 0;

    std::array<WheelDiagnosticData, 4> wheels{};

    bool geometryValid = false;

    bool stateValid = false;

    bool contactsValid = false;
};


class WheelEncoderDiagnostics {
public:

    // Minimum reference speed for slip estimation.
    static constexpr double MinimumSlipSpeed = 0.5;

    static WheelEncoderDiagnosticsData calculate(
        const WheelEncoderData& measurement,
        const GroundTruthData& gt,
        const VehicleGeometry& geometry)
    {
        WheelEncoderDiagnosticsData result;

        result.timestamp = measurement.timestamp;

        result.sequence = measurement.sequence;

        result.geometryValid =
            geometry.isInitialized();

        const bool synchronized =
            std::isfinite(measurement.timestamp) &&
            std::isfinite(gt.timestamp) &&
            std::abs(
                measurement.timestamp - gt.timestamp
            ) < 1e-9;

        result.stateValid =
            synchronized && gt.stateValid;

        result.contactsValid =
            synchronized && gt.contactsValid;

        if (!measurement.valid ||
            !result.geometryValid ||
            !result.stateValid) {

            return result;
        }

        for (std::size_t i = 0; i < 4; ++i) {

            const auto& wheel =
                measurement.wheels[i];

            const auto& wheelGeometry =
                geometry.wheels()[i];

            const auto& position =
                wheelGeometry.position;

            const auto& contact =
                gt.wheels[i];

            auto& diagnostic =
                result.wheels[i];

            if (!wheel.valid ||
                !wheelGeometry.valid ||
                !std::isfinite(
                    wheel.linearVelocity)) {

                continue;
            }

            double steering = 0.0;

            if (i == 0) {

                steering = gt.steeringFL;

            } else if (i == 1) {

                steering = gt.steeringFR;
            }

            // Rigid-body velocity at wheel centre:
            //
            // v_wheel = v_chassis + omega x position

            const double localVx =
                gt.linearVelocity.x
                + gt.angularVelocity.y * position.z
                - gt.angularVelocity.z * position.y;

            const double localVy =
                gt.linearVelocity.y
                + gt.angularVelocity.z * position.x
                - gt.angularVelocity.x * position.z;

            // Project velocity onto wheel rolling axis.

            const double reference =
                localVx * std::cos(steering)
                + localVy * std::sin(steering);

            const double error =
                wheel.linearVelocity - reference;

            if (!std::isfinite(reference) ||
                !std::isfinite(error)) {

                continue;
            }

            diagnostic.referenceVelocity =
                reference;

            diagnostic.velocityError =
                error;

            diagnostic.referenceValid = true;

            // Contact-aware nominal slip estimate.

            const double denominator = std::max(
                std::abs(reference),
                std::abs(wheel.linearVelocity)
            );

            if (result.contactsValid &&
                contact.activeContacts > 0 &&
                contact.normalForce > 0.0 &&
                std::isfinite(contact.normalForce) &&
                std::isfinite(denominator) &&
                std::abs(reference) >=
                    MinimumSlipSpeed) {

                const double slip =
                    error / denominator;

                if (std::isfinite(slip)) {

                    diagnostic.slipRatio = slip;

                    diagnostic.slipValid = true;
                }
            }
        }

        return result;
    }
};
