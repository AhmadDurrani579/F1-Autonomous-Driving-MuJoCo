#pragma once

#include <vector>
#include <string>
#include <cstdint>
#include <cstddef>
#include <cmath>

struct CameraFrame {

    // Measurement metadata

    double timestamp = 0.0;

    std::uint64_t sequence = 0;

    std::string frameId = "front_rgb_optical";

    // Image properties

    int width = 0;
    int height = 0;

    int channels = 3;

    std::string encoding = "rgb8";

    // Row-major RGB image, top-left origin

    std::vector<std::uint8_t> pixels;

    // Acquisition performance

    double acquisitionTimeMs = 0.0;

    bool valid = false;

    std::size_t rowStride() const noexcept
    {
        if (width <= 0 ||
            width > 4096 ||
            channels != 3) {

            return 0;
        }

        return static_cast<std::size_t>(width) *
               static_cast<std::size_t>(channels);
    }

    std::size_t expectedSize() const noexcept
    {
        if (height <= 0 || height > 2160) {
            return 0;
        }

        return rowStride() *
               static_cast<std::size_t>(height);
    }

    bool isValid() const noexcept
    {
        return valid &&

               sequence > 0 &&

               std::isfinite(timestamp) &&

               timestamp >= 0.0 &&

               !frameId.empty() &&

               channels == 3 &&

               encoding == "rgb8" &&

               expectedSize() > 0 &&

               pixels.size() == expectedSize() &&

               std::isfinite(acquisitionTimeMs) &&

               acquisitionTimeMs >= 0.0;
    }

    void clear() noexcept
    {
        timestamp = 0.0;
        sequence = 0;

        width = 0;
        height = 0;

        acquisitionTimeMs = 0.0;

        valid = false;

        pixels.clear();
    }
};