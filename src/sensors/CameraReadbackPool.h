#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <stdexcept>
#include <vector>

namespace f1 {

class CameraReadbackPool {

private:

    enum class Status {
        Free,
        InFlight,
        Ready,
        Processing
    };

    struct SharedState;

    struct Slot {

        std::vector<std::uint8_t> pixels;

        Status status = Status::Free;

        double timestamp = 0.0;

        std::uint64_t sequence = 0;
        std::uint64_t ticket = 0;

        bool discard = false;

        // Retain buffer storage until the GPU callback.
        std::shared_ptr<SharedState> keepAlive;
    };

    struct SharedState {

        std::mutex mutex;

        std::array<Slot, 3> slots;

        int width = 0;
        int height = 0;

        std::uint64_t nextTicket = 0;
        std::uint64_t dropped = 0;
        std::uint64_t completed = 0;
        std::uint64_t rejected = 0;
    };

public:

    static constexpr std::size_t kBufferCount = 3;

    struct Submission {

        std::uint8_t* pixels = nullptr;

        std::size_t numBytes = 0;

        void* userData = nullptr;

        std::uint64_t ticket = 0;
    };

    struct FrameView {

        int width = 0;
        int height = 0;

        double timestamp = 0.0;

        std::uint64_t sequence = 0;

        std::span<const std::uint8_t> rgba;
    };

    struct Statistics {

        std::size_t free = 0;
        std::size_t inFlight = 0;
        std::size_t ready = 0;
        std::size_t processing = 0;

        std::uint64_t dropped = 0;
        std::uint64_t completed = 0;
        std::uint64_t rejected = 0;
    };

    // ========================================================
    // Initialization
    // ========================================================

    CameraReadbackPool(int width, int height)
        : state_(std::make_shared<SharedState>())
    {
        if (width <= 0 || height <= 0) {

            throw std::invalid_argument(
                "Invalid camera readback dimensions"
            );
        }

        const auto w =
            static_cast<std::size_t>(width);

        const auto h =
            static_cast<std::size_t>(height);

        constexpr auto maxSize =
            std::numeric_limits<std::size_t>::max();

        if (w > maxSize / h ||
            w * h > maxSize / 4) {

            throw std::overflow_error(
                "Camera buffer size overflow"
            );
        }

        const std::size_t numBytes = w * h * 4;

        state_->width = width;
        state_->height = height;

        // Allocate the three RGBA buffers once.

        for (auto& slot : state_->slots) {

            slot.pixels.resize(numBytes);
        }
    }

    CameraReadbackPool(
        const CameraReadbackPool&
    ) = delete;

    CameraReadbackPool& operator=(
        const CameraReadbackPool&
    ) = delete;

    // ========================================================
    // Reserve a destination buffer
    // ========================================================

    std::optional<Submission> acquire(
        double timestamp,
        std::uint64_t sequence)
    {
        auto state = state_;

        std::lock_guard lock(state->mutex);

        if (!std::isfinite(timestamp) ||
            sequence == 0) {

            ++state->rejected;

            return std::nullopt;
        }

        for (auto& slot : state->slots) {

            if (slot.status != Status::Free) {
                continue;
            }

            slot.status = Status::InFlight;

            slot.timestamp = timestamp;
            slot.sequence = sequence;

            slot.ticket = ++state->nextTicket;

            slot.discard = false;

            // Ensure storage survives an outstanding callback.

            slot.keepAlive = state;

            return Submission{
                slot.pixels.data(),
                slot.pixels.size(),
                &slot,
                slot.ticket
            };
        }

        // No available buffer. Drop the capture.

        ++state->dropped;

        return std::nullopt;
    }

    // ========================================================
    // Native GPU completion callback
    // ========================================================

    static void onReadbackComplete(
        void* buffer,
        std::size_t numBytes,
        void* userData) noexcept
    {
        if (userData == nullptr) {
            return;
        }

        auto* slot = static_cast<Slot*>(userData);

        // Retain the shared storage during callback execution.

        auto state = slot->keepAlive;

        if (!state) {
            return;
        }

        std::lock_guard lock(state->mutex);

        if (slot->status != Status::InFlight) {
            return;
        }

        const bool valid =
            buffer == slot->pixels.data() &&
            numBytes == slot->pixels.size();

        if (!valid) {

            slot->status = Status::Free;

            ++state->rejected;

        } else if (slot->discard) {

            slot->status = Status::Free;

        } else {

            slot->status = Status::Ready;

            ++state->completed;
        }

        slot->keepAlive.reset();
    }

    // ========================================================
    // Cancel a request that was NOT submitted to the GPU
    // ========================================================

    bool cancel(const Submission& submission)
    {
        auto state = state_;

        std::lock_guard lock(state->mutex);

        for (auto& slot : state->slots) {

            if (&slot != submission.userData ||
                slot.ticket != submission.ticket ||
                slot.status != Status::InFlight) {

                continue;
            }

            slot.status = Status::Free;

            slot.keepAlive.reset();

            return true;
        }

        return false;
    }

    // ========================================================
    // Consume the oldest completed image
    // ========================================================

    template <typename Consumer>
    bool consumeReady(Consumer&& consumer)
    {
        auto state = state_;

        Slot* selected = nullptr;

        {
            std::lock_guard lock(state->mutex);

            for (auto& slot : state->slots) {

                if (slot.status != Status::Ready) {
                    continue;
                }

                if (selected == nullptr ||
                    slot.ticket < selected->ticket) {

                    selected = &slot;
                }
            }

            if (selected == nullptr) {
                return false;
            }

            selected->status = Status::Processing;
        }

        // Process pixels without holding the pool mutex.

        const FrameView frame{
            state->width,
            state->height,
            selected->timestamp,
            selected->sequence,
            std::span<const std::uint8_t>(
                selected->pixels.data(),
                selected->pixels.size()
            )
        };

        try {

            consumer(frame);

        } catch (...) {

            std::lock_guard lock(state->mutex);

            selected->status = Status::Free;

            throw;
        }

        {
            std::lock_guard lock(state->mutex);

            selected->status = Status::Free;
        }

        return true;
    }

    // ========================================================
    // Invalidate frames during simulation reset
    // ========================================================

    void reset()
    {
        auto state = state_;

        std::lock_guard lock(state->mutex);

        for (auto& slot : state->slots) {

            if (slot.status == Status::InFlight) {

                // Do not release memory still used by the GPU.

                slot.discard = true;

            } else if (slot.status == Status::Ready) {

                slot.status = Status::Free;
            }
        }
    }

    // ========================================================
    // Runtime statistics
    // ========================================================

    Statistics statistics() const
    {
        auto state = state_;

        std::lock_guard lock(state->mutex);

        Statistics result;

        for (const auto& slot : state->slots) {

            switch (slot.status) {

                case Status::Free:
                    ++result.free;
                    break;

                case Status::InFlight:
                    ++result.inFlight;
                    break;

                case Status::Ready:
                    ++result.ready;
                    break;

                case Status::Processing:
                    ++result.processing;
                    break;
            }
        }

        result.dropped = state->dropped;
        result.completed = state->completed;
        result.rejected = state->rejected;

        return result;
    }

private:

    std::shared_ptr<SharedState> state_;
};

}  // namespace f1