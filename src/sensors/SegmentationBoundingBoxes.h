#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <stdexcept>
#include <vector>

namespace f1 {

// Pixel bounds are half-open: [left, right) and [top, bottom).
struct SegmentationBox {
    std::size_t instance;
    int left, top, right, bottom;
    std::size_t visiblePixels;
};

// Decode exact RGBA8 segmentation IDs. For model geoms this renderer uses
// segmentation ID = geom ID + 1, with ID packed least-significant byte first
// in R, G and B. geomToInstance[geom ID] maps to an instance or -1 to ignore.
// The caller must derive and validate the mapping from the matching live model.
inline std::vector<SegmentationBox> segmentationBoundingBoxes(
    std::span<const std::uint8_t> rgba, int width, int height,
    std::span<const int> geomToInstance, std::size_t instanceCount) {
    if (width <= 0 || height <= 0) {
        throw std::invalid_argument("Invalid segmentation dimensions");
    }
    const auto w = static_cast<std::size_t>(width);
    const auto h = static_cast<std::size_t>(height);
    if (w > std::numeric_limits<std::size_t>::max() / h / 4 ||
        rgba.size() != w * h * 4) {
        throw std::invalid_argument("Invalid segmentation buffer size");
    }
    for (const int instance : geomToInstance) {
        if (instance < -1 ||
            (instance >= 0 && static_cast<std::size_t>(instance) >= instanceCount)) {
            throw std::invalid_argument("Invalid geometry-to-instance mapping");
        }
    }

    std::vector<SegmentationBox> boxes;
    boxes.reserve(instanceCount);
    for (std::size_t i = 0; i < instanceCount; ++i) {
        boxes.push_back({i, width, height, 0, 0, 0});
    }

    for (std::size_t y = 0; y < h; ++y) {
        for (std::size_t x = 0; x < w; ++x) {
            const std::size_t offset = (y * w + x) * 4;
            const std::uint32_t id =
                static_cast<std::uint32_t>(rgba[offset]) |
                (static_cast<std::uint32_t>(rgba[offset + 1]) << 8) |
                (static_cast<std::uint32_t>(rgba[offset + 2]) << 16);
            if (id == 0) continue;
            const auto geom = static_cast<std::size_t>(id - 1);
            if (geom >= geomToInstance.size()) continue;
            const int instance = geomToInstance[geom];
            if (instance < 0) continue;
            auto& box = boxes[static_cast<std::size_t>(instance)];
            const auto px = static_cast<int>(x);
            const auto py = static_cast<int>(y);
            box.left = std::min(box.left, px);
            box.top = std::min(box.top, py);
            box.right = std::max(box.right, px + 1);
            box.bottom = std::max(box.bottom, py + 1);
            ++box.visiblePixels;
        }
    }

    boxes.erase(std::remove_if(boxes.begin(), boxes.end(),
                               [](const auto& b) { return b.visiblePixels == 0; }),
                boxes.end());
    return boxes;
}

struct NormalizedSegmentationBox { double cx, cy, width, height; };

inline NormalizedSegmentationBox normalizeSegmentationBox(
    const SegmentationBox& box, int width, int height) {
    if (width <= 0 || height <= 0 || box.left < 0 || box.top < 0 ||
        box.right > width || box.bottom > height ||
        box.left >= box.right || box.top >= box.bottom) {
        throw std::invalid_argument("Invalid segmentation box");
    }
    return {(static_cast<double>(box.left) + box.right) / (2.0 * width),
            (static_cast<double>(box.top) + box.bottom) / (2.0 * height),
            static_cast<double>(box.right - box.left) / width,
            static_cast<double>(box.bottom - box.top) / height};
}

}  // namespace f1
