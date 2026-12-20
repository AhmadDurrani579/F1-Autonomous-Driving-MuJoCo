#pragma once

#include "LiDARSensor.h"
#include "ForwardLiDARPair.h"

#include <thread>
#include <mutex>
#include <condition_variable>
#include <memory>
#include <string>
#include <utility>
#include <chrono>

class LiDARWorker {
public:
    struct Result {
        LiDARData measurement;
        LiDARScanPose pose;
        std::string error;
        bool valid = false;
    };

    LiDARWorker() = default;

    ~LiDARWorker() {
        stop();
    }

    LiDARWorker(const LiDARWorker&) = delete;
    LiDARWorker& operator=(const LiDARWorker&) = delete;

    bool start(
        const mjModel* model,
        const LiDARConfig& config,
        std::string& error,
        bool forwardEnabled = false
    ) {
        stop();

        if (!model) {
            error = "Null LiDAR model";
            return false;
        }

        model_.reset(mj_copyModel(nullptr, model));

        if (!model_) {
            error = "Cannot copy LiDAR model";
            return false;
        }

        data_.reset(mj_makeData(model_.get()));

        if (!data_) {
            error = "Cannot allocate LiDAR data";
            stop();
            return false;
        }

        if (!sensor_.initialize(
                model_.get(), config, error)) {
            stop();
            return false;
        }

        forwardEnabled_ = forwardEnabled;
        if (forwardEnabled_ && !forwardSensor_.initialize(
                model_.get(), f1::ForwardLiDARPair::profile(config), error)) {
            stop();
            return false;
        }
        running_ = true;

        try {
            thread_ = std::jthread([this] {
                run();
            });
        } catch (const std::exception& e) {
            error = e.what();
            stop();
            return false;
        }

        return true;
    }

    bool submit(
        const mjData* source,
        double timestamp
    ) {
        std::lock_guard<std::mutex> lock(mutex_);

        if (!running_ || !source || busy_ ||
            pending_ || resultReady_) {
            return false;
        }

        // Copy while the simulation thread owns source.
        // The worker never accesses live simulation data.

        mj_copyData(
            data_.get(),
            model_.get(),
            source
        );

        timestamp_ = timestamp;
        pending_ = true;

        condition_.notify_one();

        return true;
    }

    bool tryTake(Result& output) {
        std::lock_guard<std::mutex> lock(mutex_);

        if (!resultReady_) {
            return false;
        }

        output = std::move(result_);

        resultReady_ = false;

        return true;
    }

    bool hasOutstanding() {
        std::lock_guard<std::mutex> lock(mutex_);
        return pending_ || busy_ || resultReady_;
    }

    bool waitTake(Result& output, std::chrono::milliseconds timeout) {
        std::unique_lock<std::mutex> lock(mutex_);
        if (!condition_.wait_for(lock, timeout, [this] {
                return resultReady_ || !running_ || (!pending_ && !busy_);
            }) || !resultReady_) return false;
        output = std::move(result_);
        resultReady_ = false;
        return true;
    }

    void stop() {
        {
            std::lock_guard<std::mutex> lock(mutex_);

            running_ = false;
            pending_ = false;
        }

        condition_.notify_all();

        if (thread_.joinable()) {
            thread_.join();
        }

        sensor_.reset();
        forwardSensor_.reset();
        forwardEnabled_ = false;

        data_.reset();
        model_.reset();

        busy_ = false;
        resultReady_ = false;
        result_ = Result{};
        timestamp_ = 0.0;
    }

private:
    struct ModelDeleter {
        void operator()(mjModel* model) const {
            if (model) {
                mj_deleteModel(model);
            }
        }
    };

    struct DataDeleter {
        void operator()(mjData* data) const {
            if (data) {
                mj_deleteData(data);
            }
        }
    };

    void run() {
        while (true) {
            double timestamp = 0.0;

            {
                std::unique_lock<std::mutex> lock(mutex_);

                condition_.wait(lock, [this] {
                    return !running_ || pending_;
                });

                if (!running_) {
                    return;
                }

                timestamp = timestamp_;

                pending_ = false;
                busy_ = true;
            }

            // No mutex is held during expensive raycasting.

            Result completed;

            completed.valid = sensor_.read(
                data_.get(),
                timestamp,
                completed.measurement
            );

            if (completed.valid) {
                completed.pose = sensor_.latestScanPose();
                if (forwardEnabled_) {
                    LiDARData forward;
                    completed.valid = forwardSensor_.read(
                        data_.get(), timestamp, forward) &&
                        f1::ForwardLiDARPair::attach(
                            completed.measurement, completed.pose,
                            std::move(forward), forwardSensor_.latestScanPose());
                    if (!completed.valid) {
                        completed.error = "Forward scan failed or unsynchronized: " +
                                          forwardSensor_.lastError();
                    }
                }
            } else {
                completed.error = sensor_.lastError();
            }

            {
                std::lock_guard<std::mutex> lock(mutex_);

                busy_ = false;

                if (!running_) {
                    return;
                }

                result_ = std::move(completed);
                resultReady_ = true;
                condition_.notify_all();
            }
        }
    }

    std::unique_ptr<mjModel, ModelDeleter> model_;
    std::unique_ptr<mjData, DataDeleter> data_;

    LiDARSensor sensor_;
    LiDARSensor forwardSensor_;
    bool forwardEnabled_ = false;

    std::mutex mutex_;
    std::condition_variable condition_;

    bool running_ = false;
    bool pending_ = false;
    bool busy_ = false;
    bool resultReady_ = false;

    double timestamp_ = 0.0;

    Result result_;

    std::jthread thread_;
};
