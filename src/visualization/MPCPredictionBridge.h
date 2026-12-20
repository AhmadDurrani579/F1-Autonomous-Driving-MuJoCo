#pragma once

#include "../controllers/MPCPredictionSnapshot.h"

class MPCPredictionBridge
{
public:

    static MPCPredictionBridge& instance()
    {
        static MPCPredictionBridge bridge;

        return bridge;
    }

    // Access must be protected by the existing
    // MuJoCo Studio physics synchronization.

    void publish(
        const MPCPredictionSnapshot& prediction
    ) noexcept
    {
        latest_ = prediction;
    }

    MPCPredictionSnapshot latest() const noexcept
    {
        return latest_;
    }

    void clear() noexcept
    {
        latest_.valid = false;
    }

private:

    MPCPredictionSnapshot latest_{};
};
