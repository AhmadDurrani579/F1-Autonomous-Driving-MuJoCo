#include "SensorManager.h"
#include "../planning/Phase67Config.h"
#include "../planning/Phase68Config.h"
#include "LiDARAsyncTiming.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <utility>

bool SensorManager::initialize(const mjModel* model)
{
    reset();

    const bool imuInitialized =
        imu_.initialize(model);

    const bool geometryInitialized =
        geometry_.initialize(model);

    if (geometryInitialized) {

        wheelEncoder_.initialize(
            model,
            geometry_
        );
    }

    steeringSensor_.initialize(model);

    // ==========================================
    // LiDAR initialization
    // ==========================================

    LiDARConfig lidarConfig;

    std::string lidarError;

    if (!lidarConfig.loadFromYaml(
            "config/lidar.yaml",
            lidarError
        )) {

        std::fprintf(
            stderr,
            "[F1 LIDAR] Configuration failed: %s\n",
            lidarError.c_str()
        );

    } else if (!lidarConfig.enabled) {

        std::printf(
            "[F1 LIDAR] Disabled by configuration\n"
        );

    } else if (!lidar_.initialize(
                   model,
                   lidarConfig,
                   lidarError
               )) {

        std::fprintf(
            stderr,
            "[F1 LIDAR] Initialization failed: %s\n",
            lidarError.c_str()
        );

    } else {

        lidarPeriod_ =
            lidarConfig.scanning.scanPeriod();

        const char* asyncMode =
            std::getenv("F1_LIDAR_ASYNC");

        if (asyncMode &&
            std::string(asyncMode) == "1") {

            lidarAsyncEnabled_ =
                lidarWorker_.start(
                    model,
                    lidarConfig,
                    lidarError, f1::Phase68Config::enabled()
                );

            if (!lidarAsyncEnabled_) {
                std::fprintf(
                    stderr,
                    "[F1 LIDAR ASYNC] Startup failed: %s\\n",
                    lidarError.c_str()
                );

                // Avoid silently returning to blocking mode.
                lidar_.reset();
                lidarPeriod_ = 0.0;
            } else {
                std::printf(
                    "[F1 LIDAR ASYNC] Worker started\\n"
                );
            }
        } else if (f1::Phase68Config::enabled()) {
            // Do not silently run high-speed mode with the sparse profile.
            lidar_.reset();
            lidarPeriod_ = 0.0;
            std::fprintf(stderr, "[F1 FORWARD SCAN] async acquisition required\n");
        } else {
            std::printf(
                "[F1 LIDAR] Synchronous mode\\n"
            );
        }

        std::printf(
            "[F1 LIDAR] Initialized: "
            "%s %s, "
            "%zu rays, "
            "%.2f Hz\n",

            lidarConfig.hardware.manufacturer.c_str(),
            lidarConfig.hardware.model.c_str(),
            lidar_.rayCount(),
            lidar_.frequency()
        );
    }

    // Preserve the existing IMU initialization
    // return-value contract.

    return imuInitialized;
}

bool SensorManager::update(
    const mjData* data,
    double sensorTimestamp
)
{
    wheelEncoderUpdated_ = false;
    steeringUpdated_ = false;

    if (!data ||
        !std::isfinite(sensorTimestamp)) {

        return false;
    }

    if (!imu_.isInitialized() &&
        !wheelEncoder_.isInitialized() &&
        !steeringSensor_.isInitialized()) {

        return false;
    }

    constexpr double epsilon = 1e-9;

    // ==========================================
    // Initialize clock or detect simulation reset
    // ==========================================

    if (!clockInitialized_ ||
        sensorTimestamp < lastUpdateTime_ - epsilon) {

        nextIMUTime_ = sensorTimestamp;
        nextWheelEncoderTime_ = sensorTimestamp;

        imuSampleCount_ = 0;
        wheelEncoderSampleCount_ = 0;
        steeringSampleCount_ = 0;

        latestIMU_ = IMUData{};
        latestWheelEncoder_ = WheelEncoderData{};
        latestSteering_ = SteeringData{};

        clockInitialized_ = true;
    }

    lastUpdateTime_ = sensorTimestamp;

    bool imuUpdated = false;

    // ==========================================
    // IMU acquisition: 250 Hz
    // ==========================================

    if (imu_.isInitialized() &&
        sensorTimestamp + epsilon >= nextIMUTime_) {

        // Advance schedule without artificial
        // catch-up measurements.
        do {
            nextIMUTime_ += imuPeriod_;
        } while (
            nextIMUTime_ <= sensorTimestamp + epsilon
        );

        IMUData measurement;

        if (imu_.read(
                data,
                sensorTimestamp,
                measurement
            )) {

            measurement.sequence = ++imuSampleCount_;

            latestIMU_ = measurement;

            imuUpdated = true;

        } else {

            latestIMU_ = measurement;
        }
    }

    // ==========================================
    // Wheel encoder acquisition: 100 Hz
    // ==========================================

    if ((wheelEncoder_.isInitialized() ||
         steeringSensor_.isInitialized()) &&
        sensorTimestamp + epsilon >=
            nextWheelEncoderTime_) {

        // Independent encoder sampling schedule.
        do {
            nextWheelEncoderTime_ +=
                wheelEncoderPeriod_;

        } while (
            nextWheelEncoderTime_ <=
                sensorTimestamp + epsilon
        );

        // ======================================
        // Wheel encoder measurements
        // ======================================

        if (wheelEncoder_.isInitialized()) {

            WheelEncoderData measurement;

            if (wheelEncoder_.read(
                    data,
                    sensorTimestamp,
                    measurement
                )) {

                measurement.sequence =
                    ++wheelEncoderSampleCount_;

                latestWheelEncoder_ = measurement;

                wheelEncoderUpdated_ = true;

            } else {

                latestWheelEncoder_ = measurement;
            }
        }


        // ======================================
        // Steering angle measurements
        //
        // Same sampling event and timestamp
        // as wheel encoder acquisition.
        // ======================================

        if (steeringSensor_.isInitialized()) {

            SteeringData measurement =
                steeringSensor_.read(
                    data,
                    sensorTimestamp
                );

            if (measurement.valid) {

                measurement.sequence =
                    ++steeringSampleCount_;

                steeringUpdated_ = true;
            }

            latestSteering_ = measurement;

            // F1_STEERING_SYNC_DIAGNOSTICS

            if (steeringUpdated_ &&
                steeringSampleCount_ % 100 == 1) {

                const bool synchronized =
                    wheelEncoderUpdated_ &&
                    latestWheelEncoder_.valid &&
                    std::abs(
                        latestSteering_.timestamp -
                        latestWheelEncoder_.timestamp
                    ) <= epsilon;

                std::printf(
                    "[F1 STEERING] "
                    "t=%.6f "
                    "samples=%llu "
                    "encoder_samples=%llu "
                    "fl=%.6f rad "
                    "fr=%.6f rad "
                    "dt=%.9f s "
                    "valid=%d "
                    "sync=%d\n",

                    latestSteering_.timestamp,

                    static_cast<unsigned long long>(
                        steeringSampleCount_
                    ),

                    static_cast<unsigned long long>(
                        wheelEncoderSampleCount_
                    ),

                    latestSteering_.frontLeftAngle,
                    latestSteering_.frontRightAngle,

                    latestSteering_.timestamp -
                    latestWheelEncoder_.timestamp,

                    static_cast<int>(
                        latestSteering_.valid
                    ),

                    static_cast<int>(
                        synchronized
                    )
                );
            }

        }
    }

    // Existing Studio integration expects true
    // only for a newly acquired IMU sample.
    return imuUpdated;
}

void SensorManager::reset()
{
    lidarWorker_.stop();

    lidarAsyncEnabled_ = false;
    lidarSubmitted_ = 0;
    lidarSkipped_ = 0;
    lidarWaitedSequence_ = 0;

    latestLiDARPose_ = LiDARScanPose{};
    lidarLastError_.clear();

    imu_.reset();

    wheelEncoder_.reset();

    steeringSensor_.reset();

    lidar_.reset();

    geometry_.reset();

    // ==========================================
    // Reset measurements
    // ==========================================

    latestIMU_ = IMUData{};

    latestWheelEncoder_ = WheelEncoderData{};

    latestSteering_ = SteeringData{};

    latestLiDAR_ = LiDARData{};

    // ==========================================
    // Reset acquisition schedules
    // ==========================================

    nextIMUTime_ = 0.0;

    nextWheelEncoderTime_ = 0.0;

    nextLiDARTime_ = 0.0;

    lidarPeriod_ = 0.0;

    lastUpdateTime_ = 0.0;

    lastLiDARUpdateTime_ = 0.0;

    // ==========================================
    // Reset state flags
    // ==========================================

    clockInitialized_ = false;

    wheelEncoderUpdated_ = false;

    steeringUpdated_ = false;

    lidarClockInitialized_ = false;

    lidarUpdated_ = false;

    // ==========================================
    // Reset sample counters
    // ==========================================

    imuSampleCount_ = 0;

    wheelEncoderSampleCount_ = 0;

    steeringSampleCount_ = 0;

    lidarSampleCount_ = 0;
}

bool SensorManager::updateLiDAR(
    mjData* data,
    double sensorTimestamp)
{
    lidarUpdated_ = false;

    // ==========================================
    // Validate acquisition state
    // ==========================================

    if (!data ||
        !std::isfinite(sensorTimestamp) ||
        !lidar_.isInitialized() ||
        !std::isfinite(lidarPeriod_) ||
        lidarPeriod_ <= 0.0) {

        return false;
    }

    constexpr double epsilon = 1e-9;

    // ==========================================
    // Initialize clock or detect simulation reset
    // ==========================================

    if (lidarAsyncEnabled_ &&
        lidarClockInitialized_ &&
        sensorTimestamp <
            lastLiDARUpdateTime_ - epsilon) {

        // Discard all work from the previous timeline.
        lidarWorker_.stop();

        // Require the existing plugin reinitialization path.
        lidarAsyncEnabled_ = false;
        lidar_.reset();
        latestLiDAR_ = LiDARData{};
        latestLiDARPose_ = LiDARScanPose{};

        std::fprintf(
            stderr,
            "[F1 LIDAR ASYNC] Clock reset; reinitialize sensors\\n"
        );

        return false;
    }

    if (!lidarClockInitialized_ ||
        sensorTimestamp <
            lastLiDARUpdateTime_ - epsilon) {

        nextLiDARTime_ = sensorTimestamp;

        lidarSampleCount_ = 0;
        lidarWaitedSequence_ = 0;

        latestLiDAR_.valid = false;
        latestLiDAR_.points.clear();
        latestLiDAR_.forwardPoints.clear();
        latestLiDAR_.forwardRanges.clear();
        latestLiDAR_.forwardRayStatuses.clear();
        latestLiDAR_.forwardMaxRange=0;
        latestLiDAR_.corridorProbe={};
        latestLiDAR_.forwardValid = false;
        latestLiDAR_.forwardRayCount = 0;
        latestLiDAR_.ranges.clear();
        latestLiDAR_.rayStatuses.clear();
        latestLiDAR_.rayMinimumRangeM = 0.0;
        latestLiDAR_.rayMaximumRangeM = 0.0;

        latestLiDAR_.sequence = 0;
        latestLiDAR_.totalRays = 0;
        latestLiDAR_.validPoints = 0;

        lidarClockInitialized_ = true;
    }

    lastLiDARUpdateTime_ = sensorTimestamp;

    // ==========================================
    // Asynchronous LiDAR acquisition
    // ==========================================

    if (lidarAsyncEnabled_) {

        LiDARWorker::Result completed;

        const bool bounded = f1::Phase67Config::enabled();
        bool received = lidarWorker_.tryTake(completed);
        if (bounded && !received && lidarWorker_.hasOutstanding() &&
            f1::LiDARAsyncTiming::shouldWait(
                sensorTimestamp, latestLiDAR_.timestamp, latestLiDAR_.valid,
                latestLiDAR_.sequence, lidarWaitedSequence_)) {
            lidarWaitedSequence_ = latestLiDAR_.sequence;
            received = lidarWorker_.waitTake(completed,
                std::chrono::milliseconds(f1::LiDARAsyncTiming::waitMilliseconds));
            std::printf("[F1 LIDAR BACKPRESSURE] t=%.3f received=%d\n",
                        sensorTimestamp, static_cast<int>(received));
        }
        if (received) {

            if (completed.valid && completed.pose.valid &&
                (!bounded || f1::LiDARAsyncTiming::accept(sensorTimestamp,
                    completed.measurement.timestamp, completed.pose.timestamp,
                    latestLiDAR_.valid, latestLiDAR_.timestamp))) {

                latestLiDAR_ =
                    std::move(completed.measurement);

                latestLiDARPose_ = completed.pose;

                latestLiDAR_.sequence =
                    ++lidarSampleCount_;

                lidarLastError_.clear();
                lidarUpdated_ = true;

                if (lidarSampleCount_ % 10 == 1) {
                    if (latestLiDAR_.forwardValid) {
                        std::printf("[F1 FORWARD SCAN] t=%.6f seq=%llu rays=%zu points=%zu pair_ms=%.3f age_ms=%.3f valid=1\n",
                            latestLiDAR_.timestamp,
                            static_cast<unsigned long long>(latestLiDAR_.sequence),
                            latestLiDAR_.forwardRayCount, latestLiDAR_.forwardPoints.size(),
                            latestLiDAR_.acquisitionTimeMs,
                            1000.0*(sensorTimestamp-latestLiDAR_.timestamp));
                    }

                    const double ageMs =
                        1000.0 * (
                            sensorTimestamp -
                            latestLiDAR_.timestamp
                        );

                    std::printf(
                        "[F1 LIDAR ASYNC] "
                        "t=%.6f samples=%llu "
                        "points=%zu acquisition=%.3f ms "
                        "age_sim=%.3f ms "
                        "submitted=%llu skipped=%llu\\n",

                        latestLiDAR_.timestamp,

                        static_cast<unsigned long long>(
                            lidarSampleCount_),

                        latestLiDAR_.validPoints,

                        latestLiDAR_.acquisitionTimeMs,

                        ageMs,

                        static_cast<unsigned long long>(
                            lidarSubmitted_),

                        static_cast<unsigned long long>(
                            lidarSkipped_)
                    );
                }

            } else {
                lidarLastError_ = completed.error;

                std::fprintf(
                    stderr,
                    "[F1 LIDAR ASYNC] Invalid scan: %s\\n",
                    lidarLastError_.c_str()
                );
            }
        }

        // Schedule using simulation time.
        // Skip missed deadlines rather than queue old scans.

        if (sensorTimestamp + epsilon >= nextLiDARTime_) {

            const bool submitted = lidarWorker_.submit(data, sensorTimestamp);
            if (submitted) ++lidarSubmitted_;
            else ++lidarSkipped_;
            // In Phase 67 retry the current acquisition slot as soon as
            // the worker frees up, instead of losing a full extra period.
            if (f1::LiDARAsyncTiming::advanceSlot(submitted, bounded)) {
                do {
                    nextLiDARTime_ += lidarPeriod_;
                } while (nextLiDARTime_ <= sensorTimestamp + epsilon);
            }
        }

        return lidarUpdated_;
    }

    // ==========================================
    // Check independent LiDAR schedule
    // ==========================================

    if (sensorTimestamp + epsilon <
        nextLiDARTime_) {

        return false;
    }

    // Advance schedule without generating
    // artificial catch-up measurements.

    do {

        nextLiDARTime_ += lidarPeriod_;

    } while (
        nextLiDARTime_ <=
            sensorTimestamp + epsilon
    );

    // ==========================================
    // LiDAR acquisition
    // ==========================================

    if (!lidar_.read(
            data,
            sensorTimestamp,
            latestLiDAR_
        )) {

        lidarLastError_ = lidar_.lastError();

        std::fprintf(
            stderr,
            "[F1 LIDAR] Acquisition failed: %s\n",
            lidar_.lastError().c_str()
        );

        return false;
    }

    latestLiDARPose_ = lidar_.latestScanPose();
    lidarLastError_.clear();

    latestLiDAR_.sequence =
        ++lidarSampleCount_;

    lidarUpdated_ = true;

    // ==========================================
    // LiDAR diagnostics
    // Print once every 10 successful scans.
    // ==========================================

    if (lidarSampleCount_ % 10 == 1) {

        const double validRatio =
            latestLiDAR_.totalRays > 0
                ? 100.0 *
                  latestLiDAR_.validPoints /
                  latestLiDAR_.totalRays
                : 0.0;

        std::printf(
            "[F1 LIDAR] "
            "t=%.6f "
            "samples=%llu "
            "rays=%zu "
            "points=%zu "
            "valid_ratio=%.2f%% "
            "acquisition=%.3f ms\n",

            latestLiDAR_.timestamp,

            static_cast<unsigned long long>(
                lidarSampleCount_
            ),

            latestLiDAR_.totalRays,

            latestLiDAR_.validPoints,

            validRatio,

            latestLiDAR_.acquisitionTimeMs
        );
    }

    return true;
}