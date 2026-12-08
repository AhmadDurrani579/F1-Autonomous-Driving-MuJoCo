#include "IMURecorder.h"

#include <cmath>
#include <filesystem>
#include <iomanip>
#include <locale>
#include <limits>

IMURecorder::~IMURecorder()
{
    stop();
}

bool IMURecorder::start(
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

    // Prevent accidental overwriting of recordings.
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

    file_ << "timestamp,"
          << "sequence,"
          << "ax,ay,az,"
          << "gx,gy,gz,"
          << "valid,"
          << "gt_x,gt_y,gt_z,"
          << "gt_roll,gt_pitch,gt_yaw,"
          << "gt_vx,gt_vy,gt_vz,"
          << "gt_wx,gt_wy,gt_wz,"
          << "gt_steering_fl,gt_steering_fr,"
          << "fl_active,fr_active,rl_active,rr_active,"
          << "fl_detected,fr_detected,rl_detected,rr_detected,"
          << "fl_normal_n,fr_normal_n,rl_normal_n,rr_normal_n,"
          << "fl_tangential_n,fr_tangential_n,"
          << "rl_tangential_n,rr_tangential_n,"
          << "gt_state_valid,gt_contacts_valid\n";

    if (!file_.good()) {
        stop();
        return false;
    }

    filename_ = filename;

    return true;
}

bool IMURecorder::record(
    const IMUData& measurement,
    const GroundTruthData& groundTruth)
{
    if (!isRecording()) {
        return false;
    }

    if (!std::isfinite(
            measurement.timestamp)) {
        return false;
    }

    const auto& a =
        measurement.linearAcceleration;

    const auto& g =
        measurement.angularVelocity;

    file_ << measurement.timestamp << ','
          << measurement.sequence << ','
          << a.x << ','
          << a.y << ','
          << a.z << ','
          << g.x << ','
          << g.y << ','
          << g.z << ','
          << static_cast<int>(
                 measurement.valid);

    const auto& gt = groundTruth;

    const bool synchronized =
        std::abs(
            measurement.timestamp - gt.timestamp
        ) < 1e-9;

    const double nan =
        std::numeric_limits<double>::quiet_NaN();

    const bool stateValid =
        synchronized && gt.stateValid;

    const bool contactsValid =
        synchronized && gt.contactsValid;

    auto stateValue = [&](double value) {
        return stateValid ? value : nan;
    };

    file_ << ','
          << stateValue(gt.position.x) << ','
          << stateValue(gt.position.y) << ','
          << stateValue(gt.position.z) << ','
          << stateValue(gt.orientation.x) << ','
          << stateValue(gt.orientation.y) << ','
          << stateValue(gt.orientation.z) << ','
          << stateValue(gt.linearVelocity.x) << ','
          << stateValue(gt.linearVelocity.y) << ','
          << stateValue(gt.linearVelocity.z) << ','
          << stateValue(gt.angularVelocity.x) << ','
          << stateValue(gt.angularVelocity.y) << ','
          << stateValue(gt.angularVelocity.z) << ','
          << stateValue(gt.steeringFL) << ','
          << stateValue(gt.steeringFR);

    for (const auto& wheel : gt.wheels) {
        file_ << ',' << (
            contactsValid ? wheel.activeContacts : -1
        );
    }

    for (const auto& wheel : gt.wheels) {
        file_ << ',' << (
            contactsValid ? wheel.detectedContacts : -1
        );
    }

    for (const auto& wheel : gt.wheels) {
        file_ << ',' << (
            contactsValid ? wheel.normalForce : nan
        );
    }

    for (const auto& wheel : gt.wheels) {
        file_ << ',' << (
            contactsValid ? wheel.tangentialForce : nan
        );
    }

    file_ << ',' << static_cast<int>(stateValid)
          << ',' << static_cast<int>(contactsValid)
          << '\n';

    if (!file_.good()) {
        stop();
        return false;
    }

    ++recordedSamples_;

    if (recordedSamples_ %
            flushInterval_ == 0) {

        file_.flush();

        if (!file_.good()) {
            stop();
            return false;
        }
    }

    return true;
}

void IMURecorder::stop()
{
    if (file_.is_open()) {

        file_.flush();

        file_.close();
    }
}

bool IMURecorder::isRecording() const
{
    return file_.is_open() && file_.good();
}
