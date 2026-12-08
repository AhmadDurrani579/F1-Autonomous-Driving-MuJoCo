#include "WheelEncoderRecorder.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <limits>
#include <locale>

namespace {

constexpr std::array<const char*, 4> wheelNames{
    "fl", "fr", "rl", "rr"
};


}  // namespace


WheelEncoderRecorder::~WheelEncoderRecorder()
{
    stop();
}


bool WheelEncoderRecorder::start(
    const std::string& filename)
{
    stop();

    recordedSamples_ = 0;
    filename_.clear();
    file_.clear();

    const std::filesystem::path path(filename);

    std::error_code error;

    if (path.has_parent_path()) {

        std::filesystem::create_directories(
            path.parent_path(),
            error
        );

        if (error) {
            return false;
        }
    }

    // Prevent accidental overwriting.
    if (std::filesystem::exists(path, error)
        || error) {

        return false;
    }

    file_.open(
        filename,
        std::ios::out | std::ios::trunc
    );

    if (!file_.is_open()) {
        return false;
    }

    file_.imbue(std::locale::classic());

    file_ << std::fixed
          << std::setprecision(9);

    file_ << "timestamp,sequence,valid,"
          << "gt_vx,gt_vy,gt_vz,"
          << "gt_wx,gt_wy,gt_wz,"
          << "gt_steering_fl,gt_steering_fr,"
          << "gt_state_valid,gt_contacts_valid";

    for (const auto* name : wheelNames) {

        file_ << ',' << name << "_angle_rad"
              << ',' << name << "_omega_rad_s"
              << ',' << name << "_speed_m_s"
              << ',' << name << "_reference_m_s"
              << ',' << name << "_error_m_s"
              << ',' << name << "_slip_ratio"
              << ',' << name << "_slip_valid"
              << ',' << name << "_active"
              << ',' << name << "_detected"
              << ',' << name << "_normal_n"
              << ',' << name << "_tangential_n"
              << ',' << name << "_valid";
    }

    file_ << '\n';

    if (!file_.good()) {
        stop();
        return false;
    }

    filename_ = filename;

    return true;
}


bool WheelEncoderRecorder::record(
    const WheelEncoderData& measurement,
    const GroundTruthData& gt,
    const WheelEncoderDiagnosticsData& diagnostics)
{
    if (!isRecording() ||
        !measurement.valid ||
        !std::isfinite(measurement.timestamp) ||
        !std::isfinite(diagnostics.timestamp) ||
        measurement.sequence != diagnostics.sequence ||
        std::abs(
            measurement.timestamp -
            diagnostics.timestamp
        ) >= 1e-9) {

        return false;
    }

    const double nan =
        std::numeric_limits<double>::quiet_NaN();

    const bool synchronized =
        std::abs(
            measurement.timestamp - gt.timestamp
        ) < 1e-9;

    const bool stateValid =
        synchronized && gt.stateValid;

    const bool contactsValid =
        synchronized && gt.contactsValid;

    auto stateValue = [&](double value) {

        return stateValid ? value : nan;
    };

    file_ << measurement.timestamp
          << ',' << measurement.sequence
          << ',' << static_cast<int>(measurement.valid)

          << ',' << stateValue(gt.linearVelocity.x)
          << ',' << stateValue(gt.linearVelocity.y)
          << ',' << stateValue(gt.linearVelocity.z)

          << ',' << stateValue(gt.angularVelocity.x)
          << ',' << stateValue(gt.angularVelocity.y)
          << ',' << stateValue(gt.angularVelocity.z)

          << ',' << stateValue(gt.steeringFL)
          << ',' << stateValue(gt.steeringFR)

          << ',' << static_cast<int>(stateValid)
          << ',' << static_cast<int>(contactsValid);

    for (std::size_t i = 0; i < 4; ++i) {

        const auto& wheel = measurement.wheels[i];
        const auto& contact = gt.wheels[i];

        const auto& diagnostic =
            diagnostics.wheels[i];

        const double reference =
            diagnostic.referenceVelocity;

        const double discrepancy =
            diagnostic.velocityError;

        const double slipRatio =
            diagnostic.slipRatio;

        const bool slipValid =
            diagnostic.slipValid;

        file_ << ',' << wheel.angularPosition
              << ',' << wheel.angularVelocity
              << ',' << wheel.linearVelocity

              << ',' << reference
              << ',' << discrepancy
              << ',' << slipRatio
              << ',' << static_cast<int>(slipValid)

              << ',' << (
                  contactsValid
                      ? contact.activeContacts : -1
              )

              << ',' << (
                  contactsValid
                      ? contact.detectedContacts : -1
              )

              << ',' << (
                  contactsValid
                      ? contact.normalForce : nan
              )

              << ',' << (
                  contactsValid
                      ? contact.tangentialForce : nan
              )

              << ',' << static_cast<int>(wheel.valid);
    }

    file_ << '\n';

    if (!file_.good()) {
        stop();
        return false;
    }

    if ((recordedSamples_ + 1) %
            flushInterval_ == 0) {

        file_.flush();

        if (!file_.good()) {
            stop();
            return false;
        }
    }

    ++recordedSamples_;

    return true;
}


void WheelEncoderRecorder::stop()
{
    if (file_.is_open()) {

        file_.flush();
        file_.close();
    }
}


bool WheelEncoderRecorder::isRecording() const
{
    return file_.is_open() && file_.good();
}
