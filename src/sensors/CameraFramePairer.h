#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace f1 {

// Single-coordinator-thread helper: native callbacks must only complete their
// readback pools. Submit pool-consumed frames here from one coordinator thread.
// Pair keys and timestamps verify metadata consistency; the caller must ensure
// both views were rendered from the same scene and camera state.
class CameraFramePairer {
public:
    enum class Kind { kRgb, kSegmentationRgba };
    enum class Result { kWaiting, kReady, kRejected };

    struct Image {
        int width = 0;
        int height = 0;
        std::vector<std::uint8_t> pixels;
    };

    struct Pair {
        std::uint64_t generation = 0;
        std::uint64_t sequence = 0;
        double timestamp = 0;
        Image rgb;
        Image segmentation;
        std::vector<int> geomToInstance;
        std::vector<std::string> instanceNames;
    };

    struct Outcome {
        Result result = Result::kRejected;
        std::optional<Pair> pair;
    };

    explicit CameraFramePairer(std::uint64_t generation, std::size_t capacity = 2)
        : generation_(generation), capacity_(capacity) {
        if (generation == 0 || capacity == 0 || capacity > 16)
            throw std::invalid_argument("Invalid pairing configuration");
    }

    CameraFramePairer(const CameraFramePairer&) = delete;
    CameraFramePairer& operator=(const CameraFramePairer&) = delete;

    // Register before submitting either readback. If full, the caller must
    // skip this capture rather than blocking or reusing an in-flight buffer.
    // Geometry mapping must be copied from the live model under its lock.
    bool registerFrame(std::uint64_t generation, std::uint64_t sequence,
                       double timestamp, std::vector<int> geomToInstance,
                       std::vector<std::string> instanceNames) {
        if (generation != generation_ || sequence == 0 ||
            sequence <= lastSequence_ || !std::isfinite(timestamp) ||
            timestamp < 0 || (hasTimestamp_ && timestamp < lastTimestamp_) ||
            pending_.size() >= capacity_ || geomToInstance.empty() ||
            instanceNames.empty()) return false;
        for (std::size_t i = 0; i < instanceNames.size(); ++i) {
            if (instanceNames[i].empty()) return false;
            for (std::size_t j = 0; j < i; ++j)
                if (instanceNames[i] == instanceNames[j]) return false;
        }
        std::vector<bool> represented(instanceNames.size(), false);
        for (int instance : geomToInstance) {
            if (instance < -1 || (instance >= 0 &&
                static_cast<std::size_t>(instance) >= instanceNames.size())) return false;
            if (instance >= 0) represented[static_cast<std::size_t>(instance)] = true;
        }
        for (bool present : represented) if (!present) return false;
        Pending value;
        value.timestamp = timestamp;
        value.geomToInstance = std::move(geomToInstance);
        value.instanceNames = std::move(instanceNames);
        pending_.emplace(sequence, std::move(value));
        lastSequence_ = sequence;
        lastTimestamp_ = timestamp;
        hasTimestamp_ = true;
        return true;
    }

    // Drops the pairing entry only. The readback owner remains responsible for
    // cancelling unsubmitted reservations and draining submitted callbacks.
    bool cancel(std::uint64_t generation, std::uint64_t sequence) {
        return generation == generation_ && pending_.erase(sequence) == 1;
    }

    Outcome accept(std::uint64_t generation, std::uint64_t sequence,
                   double timestamp, Kind kind, Image image) {
        if (generation != generation_) return {};
        auto it = pending_.find(sequence);
        if (it == pending_.end()) return {};
        auto& entry = it->second;
        const bool knownKind = kind == Kind::kRgb || kind == Kind::kSegmentationRgba;
        const std::size_t channels = kind == Kind::kRgb ? 3 : 4;
        if (!knownKind || !std::isfinite(timestamp) ||
            std::abs(timestamp - entry.timestamp) > 1e-9 ||
            !validImage(image, channels)) {
            pending_.erase(it);
            return {};
        }
        auto& destination = kind == Kind::kRgb ? entry.rgb : entry.segmentation;
        if (destination.has_value()) return {};  // retain first valid packet
        destination.emplace(std::move(image));
        if (!entry.rgb || !entry.segmentation) return {Result::kWaiting, std::nullopt};

        // Different sizes are allowed, but the camera viewport aspect must match.
        const auto rgbAspect = static_cast<std::int64_t>(entry.rgb->width) *
                               entry.segmentation->height;
        const auto segAspect = static_cast<std::int64_t>(entry.segmentation->width) *
                               entry.rgb->height;
        if (rgbAspect != segAspect) {
            pending_.erase(it);
            return {};
        }
        Pair pair{generation_, sequence, entry.timestamp,
                  std::move(*entry.rgb), std::move(*entry.segmentation),
                  std::move(entry.geomToInstance), std::move(entry.instanceNames)};
        pending_.erase(it);
        return {Result::kReady, std::move(pair)};
    }

    // A strictly newer generation prevents late old callbacks being matched
    // with reused sequence numbers after model load or simulation reset.
    void reset(std::uint64_t newGeneration) {
        if (newGeneration <= generation_) throw std::invalid_argument("Generation must increase");
        pending_.clear();
        generation_ = newGeneration;
        lastSequence_ = 0;
        lastTimestamp_ = 0;
        hasTimestamp_ = false;
    }

    std::size_t pendingCount() const noexcept { return pending_.size(); }

private:
    struct Pending {
        double timestamp = 0;
        std::optional<Image> rgb, segmentation;
        std::vector<int> geomToInstance;
        std::vector<std::string> instanceNames;
    };

    static bool validImage(const Image& image, std::size_t channels) noexcept {
        if (image.width <= 0 || image.height <= 0) return false;
        const auto w = static_cast<std::size_t>(image.width);
        const auto h = static_cast<std::size_t>(image.height);
        if (w > std::numeric_limits<std::size_t>::max() / h / channels) return false;
        return image.pixels.size() == w * h * channels;
    }

    std::uint64_t generation_, lastSequence_ = 0;
    std::size_t capacity_;
    double lastTimestamp_ = 0;
    bool hasTimestamp_ = false;
    std::map<std::uint64_t, Pending> pending_;
};

}  // namespace f1
