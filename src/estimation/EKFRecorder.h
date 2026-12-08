#pragma once

#include "StateEstimator.h"

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <string>

namespace estimation {

class EKFRecorder {

public:

    EKFRecorder() = default;

    EKFRecorder(const EKFRecorder&) = delete;

    EKFRecorder& operator=(const EKFRecorder&) = delete;

    bool start(const EKFConfig& config)
    {
        stop();

        std::error_code error;

        std::filesystem::create_directories(
            config.recording.directory,
            error
        );

        if (error)
            return false;

        const auto ticks =
            std::chrono::duration_cast<
                std::chrono::nanoseconds
            >(
                std::chrono::system_clock::now()
                    .time_since_epoch()
            ).count();

        const auto filename =
            "ekf_" + std::to_string(ticks) +
            "_" + std::to_string(++session_) +
            ".csv";

        path_ = (
            std::filesystem::path(
                config.recording.directory
            ) / filename
        ).string();

        if (std::filesystem::exists(path_, error)
            || error)
            return false;

        stream_.clear();

        stream_.open(
            path_,
            std::ios::out | std::ios::trunc
        );

        if (!stream_.is_open())
            return false;

        stream_.imbue(std::locale::classic());

        stream_ << std::fixed
                << std::setprecision(12);

        flushInterval_ =
            config.recording.flushInterval;

        stream_
            << "timestamp,sequence,status,valid,"
            << "x,y,yaw,vx,vy,"
            << "bias_ax,bias_ay,bias_gz,"
            << "speed,"
            << "p_x,p_y,p_yaw,p_vx,p_vy,"
            << "p_bias_ax,p_bias_ay,p_bias_gz,"
            << "gt_valid,gt_x,gt_y,gt_yaw,"
            << "gt_vx,gt_vy,gt_gz";

        const char* wheelNames[] = {
            "fl", "fr", "rl", "rr"
        };

        for (const auto* name : wheelNames) {

            stream_
                << ',' << name << "_valid"
                << ',' << name << "_accepted"
                << ',' << name << "_gated"
                << ',' << name << "_measured"
                << ',' << name << "_predicted"
                << ',' << name << "_innovation"
                << ',' << name << "_innovation_variance"
                << ',' << name << "_measurement_variance"
                << ',' << name << "_nis";
        }

        stream_
            << ",imu_processed"
            << ",wheel_processed"
            << ",predictions"
            << ",accepted_corrections"
            << ",rejected_corrections"
            << ",gated_corrections"
            << ",numerical_failures"
            << '\n';

        stream_.flush();

        return stream_.good();
    }


    bool record(
        const StateEstimator& estimator,
        const GroundTruthData& groundTruth)
    {
        if (!stream_.is_open() ||
            !estimator.outputUpdated())
            return false;

        const auto& state =
            estimator.latestOutput();

        const auto& config =
            estimator.config();

        const auto& stats =
            estimator.statistics();

        const auto& filterStats =
            estimator.filterStatistics();

        const double nan =
            std::numeric_limits<double>::quiet_NaN();

        const bool gtValid =
            groundTruth.stateValid &&
            std::abs(
                state.timestamp -
                groundTruth.timestamp
            ) <= config.timing.timestampTolerance &&
            std::isfinite(groundTruth.position.x) &&
            std::isfinite(groundTruth.position.y) &&
            std::isfinite(groundTruth.orientation.z) &&
            std::isfinite(groundTruth.linearVelocity.x) &&
            std::isfinite(groundTruth.linearVelocity.y) &&
            std::isfinite(groundTruth.angularVelocity.z);

        stream_
            << state.timestamp
            << ',' << state.sequence
            << ',' << static_cast<int>(
                estimator.status()
            )
            << ',' << state.valid
            << ',' << state.x()
            << ',' << state.y()
            << ',' << state.yaw()
            << ',' << state.vx()
            << ',' << state.vy()
            << ',' << state.biasAx()
            << ',' << state.biasAy()
            << ',' << state.biasGz()
            << ',' << state.speed();

        for (int i = 0;
             i < StateDimension;
             ++i) {

            stream_ << ','
                    << state.covariance(i, i);
        }

        stream_
            << ',' << gtValid
            << ',' << (gtValid
                ? groundTruth.position.x : nan)
            << ',' << (gtValid
                ? groundTruth.position.y : nan)
            << ',' << (gtValid
                ? groundTruth.orientation.z : nan)
            << ',' << (gtValid
                ? groundTruth.linearVelocity.x : nan)
            << ',' << (gtValid
                ? groundTruth.linearVelocity.y : nan)
            << ',' << (gtValid
                ? groundTruth.angularVelocity.z : nan);

        for (const auto& d :
             estimator.wheelDiagnostics()) {

            stream_
                << ',' << d.valid
                << ',' << d.accepted
                << ',' << d.rejectedByGating
                << ',' << (d.valid
                    ? d.measuredVelocity : nan)
                << ',' << (d.valid
                    ? d.predictedVelocity : nan)
                << ',' << (d.valid
                    ? d.innovation : nan)
                << ',' << (d.valid
                    ? d.innovationVariance : nan)
                << ',' << (d.valid
                    ? d.measurementVariance : nan)
                << ',' << (d.valid
                    ? d.nis : nan);
        }

        stream_
            << ',' << stats.imuSamplesProcessed
            << ',' << stats.wheelSamplesProcessed
            << ',' << filterStats.predictionCount
            << ',' << stats.acceptedWheelCorrections
            << ',' << stats.rejectedWheelCorrections
            << ',' << stats.gatedWheelCorrections
            << ',' << filterStats.numericalFailures
            << '\n';

        ++rows_;

        if (flushInterval_ > 0 &&
            rows_ % flushInterval_ == 0) {

            stream_.flush();
        }

        return stream_.good();
    }


    void stop()
    {
        if (stream_.is_open()) {

            stream_.flush();

            stream_.close();
        }

        rows_ = 0;
    }


    bool isRecording() const noexcept
    {
        return stream_.is_open();
    }


    const std::string& path() const noexcept
    {
        return path_;
    }


private:

    std::ofstream stream_;

    std::string path_;

    std::size_t flushInterval_ = 100;

    std::uint64_t rows_ = 0;

    std::uint64_t session_ = 0;
};

} // namespace estimation
