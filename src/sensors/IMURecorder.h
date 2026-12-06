#pragma once

#include <cstdint>
#include <fstream>
#include <string>

#include "SensorTypes.h"

class IMURecorder {
public:
    IMURecorder() = default;

    ~IMURecorder();

    IMURecorder(const IMURecorder&) = delete;

    IMURecorder& operator=(
        const IMURecorder&
    ) = delete;

    bool start(const std::string& filename);

    bool record(
        const IMUData& measurement,
        const GroundTruthData& groundTruth
    );

    void stop();

    bool isRecording() const;

    std::uint64_t recordedSamples() const {
        return recordedSamples_;
    }

    const std::string& filename() const {
        return filename_;
    }

private:
    std::ofstream file_;

    std::string filename_;

    std::uint64_t recordedSamples_ = 0;

    static constexpr std::uint64_t
        flushInterval_ = 250;
};
