#pragma once

#include <cstdint>
#include <fstream>
#include <string>

#include "SensorTypes.h"
#include "WheelEncoderDiagnostics.h"

class WheelEncoderRecorder {
public:
    WheelEncoderRecorder() = default;

    ~WheelEncoderRecorder();

    WheelEncoderRecorder(
        const WheelEncoderRecorder&
    ) = delete;

    WheelEncoderRecorder& operator=(
        const WheelEncoderRecorder&
    ) = delete;

    bool start(const std::string& filename);

    bool record(
        const WheelEncoderData& measurement,
        const GroundTruthData& groundTruth,
        const WheelEncoderDiagnosticsData& diagnostics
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
        flushInterval_ = 100;
};
