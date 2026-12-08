#pragma once

#include "LiDARVisualizer.h"

#include <memory>
#include <mutex>
#include <utility>

// ==============================================
// Thread-safe LiDAR visualization bridge
//
// Producer: F1 simulation / sensor thread
// Consumer: Studio application rendering thread
// ==============================================

class LiDARVisualizationBridge {

public:

    using Snapshot =
        std::shared_ptr<const LiDARVisualizer>;

    // ==========================================
    // Access the shared bridge instance
    // ==========================================

    static LiDARVisualizationBridge& instance()
    {
        static LiDARVisualizationBridge bridge;

        return bridge;
    }

    // ==========================================
    // Publish an immutable point-cloud snapshot
    // ==========================================

    void publish(const LiDARVisualizer& visualizer)
    {
        // Copy outside the mutex to minimize
        // the time spent holding the lock.

        auto snapshot =
            std::make_shared<const LiDARVisualizer>(
                visualizer
            );

        std::lock_guard<std::mutex> lock(mutex_);

        latest_ = std::move(snapshot);
    }

    // ==========================================
    // Retrieve the latest completed snapshot
    // ==========================================

    Snapshot latest() const
    {
        std::lock_guard<std::mutex> lock(mutex_);

        return latest_;
    }

    // ==========================================
    // Clear visualization data
    //
    // Required during model reload and
    // simulation reset.
    // ==========================================

    void clear()
    {
        std::lock_guard<std::mutex> lock(mutex_);

        latest_.reset();
    }

    // ==========================================
    // Prevent copying or moving the bridge
    // ==========================================

    LiDARVisualizationBridge(
        const LiDARVisualizationBridge&) = delete;

    LiDARVisualizationBridge& operator=(
        const LiDARVisualizationBridge&) = delete;

    LiDARVisualizationBridge(
        LiDARVisualizationBridge&&) = delete;

    LiDARVisualizationBridge& operator=(
        LiDARVisualizationBridge&&) = delete;

private:

    LiDARVisualizationBridge() = default;

    ~LiDARVisualizationBridge() = default;

    mutable std::mutex mutex_;

    Snapshot latest_;
};