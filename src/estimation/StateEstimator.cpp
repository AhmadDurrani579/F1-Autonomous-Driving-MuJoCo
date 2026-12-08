#include "StateEstimator.h"

#include <algorithm>
#include <cmath>


namespace estimation {


// ==========================================
// Configure the state estimator
// ==========================================

bool StateEstimator::initialize(
    const EKFConfig& config,
    const EstimatorGeometry& geometry,
    std::string& error)
{
    error.clear();


    // ======================================
    // Validate EKF configuration
    // ======================================

    if (!config.validate(error)) {

        return false;
    }


    // ======================================
    // Validate output scheduling
    //
    // This implementation publishes at
    // wheel encoder acquisition events.
    // ======================================

    if (config.enabled) {

        if (!config.wheelEncoders.enabled) {

            error =
                "StateEstimator requires wheel "
                "encoder events for output scheduling.";

            return false;
        }

        if (std::abs(
                config.timing.outputFrequency -
                config.timing.wheelUpdateFrequency
            ) > 1e-9) {

            error =
                "Output frequency must match "
                "wheel update frequency.";

            return false;
        }
    }


    // ======================================
    // Validate active wheel geometry
    // ======================================

    if (config.enabled &&
        config.wheelEncoders.enabled) {

        for (std::size_t i = 0;
             i < EKFConfig::WheelCount;
             ++i) {

            if (!config.wheelEncoders.active[i]) {

                continue;
            }

            const auto& wheel = geometry[i];

            if (!wheel.valid ||
                !std::isfinite(wheel.positionX) ||
                !std::isfinite(wheel.positionY)) {

                error =
                    "Invalid estimator geometry "
                    "for active wheel index " +
                    std::to_string(i);

                return false;
            }
        }
    }


    // ======================================
    // Apply validated configuration
    // ======================================

    reset();

    config_ = config;

    geometry_ = geometry;

    configured_ = true;


    // ======================================
    // Wait for initial IMU measurement
    // ======================================

    status_ = config_.enabled
        ? EstimatorStatus::WaitingForIMU
        : EstimatorStatus::Uninitialized;

    return true;
}


// ==========================================
// Full estimator reset
// ==========================================

void StateEstimator::reset()
{
    filter_.reset();

    config_ = EKFConfig{};

    geometry_ = EstimatorGeometry{};

    heldIMU_ = EKFIMUInput{};

    hasHeldIMU_ = false;


    // Sensor sequences.

    lastIMUSequence_ = 0;

    lastWheelSequence_ = 0;


    // Sensor timestamps.

    lastIMUTimestamp_ = -1.0;

    lastWheelTimestamp_ = -1.0;

    lastEventTimestamp_ = -1.0;


    // Output state.

    latestOutput_ = EKFState{};

    nextOutputTime_ = 0.0;

    outputSequence_ = 0;

    outputUpdated_ = false;


    // Wheel diagnostics.

    wheelDiagnostics_.fill(
        EKFMeasurementDiagnostics{}
    );


    // Lifecycle and statistics.

    statistics_ = StateEstimatorStatistics{};

    status_ =
        EstimatorStatus::Uninitialized;

    lastError_.clear();

    configured_ = false;
}


// ==========================================
// Reset temporal state
//
// Used for explicit simulation clock resets.
// Preserves configuration and geometry.
// ==========================================

void StateEstimator::resetTemporalState()
{
    filter_.reset();

    heldIMU_ = EKFIMUInput{};

    hasHeldIMU_ = false;


    // Reset sensor sequence tracking.

    lastIMUSequence_ = 0;

    lastWheelSequence_ = 0;


    // Reset sensor timestamps.

    lastIMUTimestamp_ = -1.0;

    lastWheelTimestamp_ = -1.0;

    lastEventTimestamp_ = -1.0;


    // Reset published state.

    latestOutput_ = EKFState{};

    nextOutputTime_ = 0.0;

    outputSequence_ = 0;

    outputUpdated_ = false;


    // Reset measurement diagnostics.

    wheelDiagnostics_.fill(
        EKFMeasurementDiagnostics{}
    );


    // Retain lifetime estimator statistics.

    ++statistics_.clockResets;

    lastError_.clear();


    // Await the next valid IMU sample.

    status_ =
        configured_ && config_.enabled
        ? EstimatorStatus::WaitingForIMU
        : EstimatorStatus::Uninitialized;
}


// ==========================================
// Initialize mathematical EKF
//
// Called using the first valid IMU sample.
// ==========================================

bool StateEstimator::initializeFilter(
    const IMUData& measurement)
{
    if (!configured_ || !config_.enabled) {

        return false;
    }


    const EKFIMUInput input =
        makeIMUInput(measurement);


    if (!input.valid ||
        !input.allFinite() ||
        input.timestamp < 0.0 ||
        measurement.sequence == 0) {

        lastError_ =
            "Invalid initial IMU measurement.";

        status_ =
            EstimatorStatus::WaitingForIMU;

        return false;
    }


    // ======================================
    // Initialize EKF mathematical engine
    // ======================================

    std::string error;

    if (!filter_.initialize(
            config_,
            input.timestamp,
            error
        )) {

        lastError_ = error;

        status_ =
            EstimatorStatus::Faulted;

        return false;
    }


    // ======================================
    // Store first valid IMU measurement
    // ======================================

    heldIMU_ = input;

    hasHeldIMU_ = true;


    // Initialize sequence tracking.

    lastIMUSequence_ = measurement.sequence;

    lastIMUTimestamp_ = input.timestamp;

    lastEventTimestamp_ = input.timestamp;


    // Initialize output schedule.

    nextOutputTime_ = input.timestamp;


    // Estimator is initialized, but no
    // wheel correction has occurred yet.

    status_ =
        EstimatorStatus::Degraded;

    lastError_.clear();

    return true;
}




// F1_STATE_ESTIMATOR_IMU_PREDICTION


// ==========================================
// Convert sensor data into mathematical
// EKF input.
//
// No ground truth or controller commands.
// ==========================================

EKFIMUInput StateEstimator::makeIMUInput(
    const IMUData& measurement)
{
    EKFIMUInput input;

    input.timestamp =
        measurement.timestamp;

    input.ax =
        measurement.linearAcceleration.x;

    input.ay =
        measurement.linearAcceleration.y;

    input.gz =
        measurement.angularVelocity.z;

    input.valid =
        measurement.valid &&
        measurement.sequence > 0 &&
        input.timestamp >= 0.0 &&
        input.allFinite();

    return input;
}


// ==========================================
// Timestamp comparison
// ==========================================

bool StateEstimator::timestampsMatch(
    double first,
    double second) const
{
    if (!std::isfinite(first) ||
        !std::isfinite(second) ||
        first < 0.0 ||
        second < 0.0) {

        return false;
    }

    return std::abs(first - second) <=
        config_.timing.timestampTolerance;
}


// ==========================================
// Check held IMU freshness
// ==========================================

bool StateEstimator::imuFreshAt(
    double timestamp) const
{
    if (!hasHeldIMU_ ||
        !heldIMU_.valid ||
        !heldIMU_.allFinite() ||
        !std::isfinite(timestamp) ||
        timestamp < 0.0) {

        return false;
    }

    const double age =
        timestamp - heldIMU_.timestamp;

    const double tolerance =
        config_.timing.timestampTolerance;

    // Reject IMU measurements from the future.

    if (age < -tolerance) {

        return false;
    }

    // Reject excessively old IMU measurements.

    return age <=
        config_.timing.maxPredictionDt +
        tolerance;
}


// ==========================================
// Advance EKF to the requested timestamp
//
// Uses the previously held IMU input.
// ==========================================

bool StateEstimator::predictTo(
    double targetTimestamp)
{
    if (!configured_ ||
        !filter_.isInitialized()) {

        lastError_ =
            "Cannot predict: EKF not initialized.";

        return false;
    }

    if (!std::isfinite(targetTimestamp) ||
        targetTimestamp < 0.0) {

        ++statistics_.timestampRejections;

        lastError_ =
            "Invalid prediction timestamp.";

        return false;
    }

    const double currentTimestamp =
        filter_.state().timestamp;

    const double tolerance =
        config_.timing.timestampTolerance;

    const double dt =
        targetTimestamp - currentTimestamp;


    // ======================================
    // Prevent backward prediction
    // ======================================

    if (dt < -tolerance) {

        ++statistics_.timestampRejections;

        lastError_ =
            "Backward EKF prediction rejected.";

        return false;
    }


    // ======================================
    // Validate buffered IMU input
    // ======================================

    if (!imuFreshAt(targetTimestamp)) {

        ++statistics_.staleIMURejections;

        status_ =
            EstimatorStatus::Degraded;

        lastError_ =
            "Held IMU measurement unavailable "
            "or stale.";

        return false;
    }


    // ======================================
    // No prediction required
    // ======================================

    if (std::abs(dt) <= tolerance) {

        return true;
    }


    // ======================================
    // Maximum prediction interval
    // ======================================

    if (dt >
        config_.timing.maxPredictionDt +
        tolerance) {

        ++statistics_.predictionFailures;

        status_ =
            EstimatorStatus::Faulted;

        lastError_ =
            "Maximum EKF prediction interval "
            "exceeded.";

        return false;
    }


    // ======================================
    // Execute mathematical prediction
    // ======================================

    if (!filter_.predict(
            heldIMU_,
            targetTimestamp
        )) {

        ++statistics_.predictionFailures;

        status_ =
            EstimatorStatus::Faulted;

        lastError_ =
            "ExtendedKalmanFilter prediction failed.";

        return false;
    }

    return true;
}


// ==========================================
// Process incoming IMU measurement
// ==========================================

bool StateEstimator::processIMU(
    const IMUData& measurement)
{
    ++statistics_.imuSamplesReceived;


    // ======================================
    // Convert and validate input
    // ======================================

    const EKFIMUInput input =
        makeIMUInput(measurement);

    if (!input.valid ||
        !input.allFinite()) {

        ++statistics_.invalidIMUSamples;

        if (filter_.isInitialized() &&
            status_ != EstimatorStatus::Faulted) {

            status_ =
                EstimatorStatus::Degraded;
        }

        lastError_ =
            "Invalid IMU measurement.";

        return false;
    }


    // ======================================
    // Initialize on first valid measurement
    // ======================================

    if (!filter_.isInitialized()) {

        if (!initializeFilter(measurement)) {

            return false;
        }

        ++statistics_.imuSamplesProcessed;

        return true;
    }


    // ======================================
    // Reject duplicate sequence numbers
    // ======================================

    if (measurement.sequence ==
        lastIMUSequence_) {

        ++statistics_.duplicateIMUSamples;

        return false;
    }


    // ======================================
    // Reject out-of-order sequence numbers
    // ======================================

    if (measurement.sequence <
        lastIMUSequence_) {

        ++statistics_.timestampRejections;

        lastError_ =
            "Out-of-order IMU sequence.";

        return false;
    }


    // ======================================
    // Validate increasing IMU timestamps
    // ======================================

    const double tolerance =
        config_.timing.timestampTolerance;

    if (input.timestamp <=
        lastIMUTimestamp_ + tolerance) {

        ++statistics_.timestampRejections;

        lastError_ =
            "Non-increasing IMU timestamp.";

        return false;
    }


    // ======================================
    // Reject measurements older than EKF
    // ======================================

    if (input.timestamp <
        filter_.state().timestamp -
        tolerance) {

        ++statistics_.timestampRejections;

        lastError_ =
            "IMU measurement older than "
            "current EKF state.";

        return false;
    }


    // ======================================
    // Advance using PREVIOUS IMU input
    //
    // Never use the newly arrived input
    // to predict earlier vehicle motion.
    // ======================================

    if (!predictTo(input.timestamp)) {

        return false;
    }


    // ======================================
    // Store NEW IMU input for future
    // prediction intervals.
    // ======================================

    heldIMU_ = input;

    hasHeldIMU_ = true;

    lastIMUSequence_ =
        measurement.sequence;

    lastIMUTimestamp_ =
        input.timestamp;

    ++statistics_.imuSamplesProcessed;

    return true;
}




// F1_STATE_ESTIMATOR_WHEEL_CORRECTION


// ==========================================
// Construct individual wheel observation
// ==========================================

EKFWheelObservation
StateEstimator::makeWheelObservation(
    const WheelEncoderData& encoder,
    const SteeringData* steering,
    std::size_t wheelIndex) const
{
    EKFWheelObservation observation;

    observation.timestamp =
        encoder.timestamp;

    observation.wheelIndex =
        wheelIndex;


    // Validate wheel index.

    if (wheelIndex >= EKFConfig::WheelCount) {

        return observation;
    }


    // Validate encoder and geometry.

    const auto& wheel =
        encoder.wheels[wheelIndex];

    const auto& geometry =
        geometry_[wheelIndex];

    if (!encoder.valid ||
        !wheel.valid ||
        !geometry.valid) {

        return observation;
    }


    // Measured rolling velocity.

    observation.velocity =
        wheel.linearVelocity;


    // Wheel position relative to chassis.

    observation.positionX =
        geometry.positionX;

    observation.positionY =
        geometry.positionY;


    // ======================================
    // Front-wheel steering measurements
    // ======================================

    if (wheelIndex == 0 ||
        wheelIndex == 1) {

        if (steering == nullptr ||
            !steering->valid ||
            steering->sequence == 0 ||
            !timestampsMatch(
                encoder.timestamp,
                steering->timestamp
            )) {

            return observation;
        }

        observation.steeringAngle =
            wheelIndex == 0
            ? steering->frontLeftAngle
            : steering->frontRightAngle;

    } else {

        // Rear wheels are non-steering.

        observation.steeringAngle = 0.0;
    }


    // Validate all mathematical inputs.

    observation.valid =
        observation.timestamp >= 0.0 &&
        observation.allFinite();

    return observation;
}


// ==========================================
// Process wheel encoder measurements
// ==========================================

bool StateEstimator::processWheelEncoders(
    const WheelEncoderData& encoder,
    const SteeringData* steering)
{
    ++statistics_.wheelSamplesReceived;

    if (steering != nullptr) {

        ++statistics_.steeringSamplesReceived;
    }


    // Clear diagnostics for this wheel event.

    wheelDiagnostics_.fill(
        EKFMeasurementDiagnostics{}
    );


    // ======================================
    // Validate encoder measurement
    // ======================================

    if (!encoder.valid ||
        encoder.sequence == 0 ||
        !std::isfinite(encoder.timestamp) ||
        encoder.timestamp < 0.0) {

        ++statistics_.invalidWheelSamples;

        if (status_ != EstimatorStatus::Faulted &&
            filter_.isInitialized()) {

            status_ =
                EstimatorStatus::Degraded;
        }

        lastError_ =
            "Invalid wheel encoder measurement.";

        return false;
    }


    // ======================================
    // Require initialized EKF
    // ======================================

    if (!filter_.isInitialized() ||
        !config_.wheelEncoders.enabled ||
        status_ == EstimatorStatus::Faulted) {

        return false;
    }


    // ======================================
    // Duplicate measurement rejection
    // ======================================

    if (encoder.sequence == lastWheelSequence_) {

        ++statistics_.duplicateWheelSamples;

        return false;
    }

    if (encoder.sequence < lastWheelSequence_) {

        ++statistics_.timestampRejections;

        lastError_ =
            "Out-of-order wheel encoder sequence.";

        return false;
    }


    // ======================================
    // Timestamp validation
    // ======================================

    const double tolerance =
        config_.timing.timestampTolerance;

    if (lastWheelTimestamp_ >= 0.0 &&
        encoder.timestamp <=
            lastWheelTimestamp_ + tolerance) {

        ++statistics_.timestampRejections;

        lastError_ =
            "Non-increasing wheel timestamp.";

        return false;
    }

    if (encoder.timestamp <
        filter_.state().timestamp - tolerance) {

        ++statistics_.timestampRejections;

        lastError_ =
            "Wheel measurement older than EKF state.";

        return false;
    }


    // ======================================
    // Validate steering measurements
    // ======================================

    const bool frontWheelsEnabled =
        config_.wheelEncoders.active[0] ||
        config_.wheelEncoders.active[1];

    bool steeringUsable = true;

    if (frontWheelsEnabled) {

        if (steering == nullptr ||
            !steering->valid ||
            steering->sequence == 0 ||
            !std::isfinite(steering->timestamp) ||
            steering->timestamp < 0.0 ||
            !std::isfinite(
                steering->frontLeftAngle
            ) ||
            !std::isfinite(
                steering->frontRightAngle
            )) {

            ++statistics_.invalidSteeringSamples;

            steeringUsable = false;

        } else if (!timestampsMatch(
                       encoder.timestamp,
                       steering->timestamp
                   )) {

            ++statistics_.synchronizationFailures;

            steeringUsable = false;
        }
    }


    // ======================================
    // Advance EKF to encoder timestamp
    // ======================================

    if (!predictTo(encoder.timestamp)) {

        return false;
    }


    // Consume this encoder event exactly once.

    lastWheelSequence_ =
        encoder.sequence;

    lastWheelTimestamp_ =
        encoder.timestamp;

    ++statistics_.wheelSamplesProcessed;


    // ======================================
    // Sequential scalar wheel corrections
    // ======================================

    std::size_t expectedCorrections = 0;

    std::size_t acceptedCorrections = 0;


    for (std::size_t i = 0;
         i < EKFConfig::WheelCount;
         ++i) {

        if (!config_.wheelEncoders.active[i]) {

            continue;
        }

        ++expectedCorrections;


        // Front wheels require steering.

        if (i < 2 && !steeringUsable) {

            continue;
        }


        // Construct mathematical observation.

        const EKFWheelObservation observation =
            makeWheelObservation(
                encoder,
                steering,
                i
            );

        if (!observation.valid) {

            continue;
        }


        // Record numerical failure counter.

        const auto numericalFailuresBefore =
            filter_.statistics().numericalFailures;


        // Apply wheel measurement correction.

        const bool accepted =
            filter_.correctWheel(
                observation,
                heldIMU_.gz
            );


        // Save per-wheel innovation diagnostics.

        wheelDiagnostics_[i] =
            filter_.lastMeasurementDiagnostics();


        // Update statistics.

        if (accepted) {

            ++acceptedCorrections;

            ++statistics_.acceptedWheelCorrections;

        } else {

            ++statistics_.rejectedWheelCorrections;

            if (wheelDiagnostics_[i].rejectedByGating) {

                ++statistics_.gatedWheelCorrections;
            }
        }


        // Numerical failures require intervention.

        if (filter_.statistics().numericalFailures >
            numericalFailuresBefore) {

            status_ =
                EstimatorStatus::Faulted;

            lastError_ =
                "Numerical wheel correction failure.";

            return false;
        }
    }


    // ======================================
    // Update estimator health
    // ======================================

    if (expectedCorrections > 0 &&
        acceptedCorrections ==
            expectedCorrections) {

        status_ =
            EstimatorStatus::Running;

        lastError_.clear();

    } else {

        status_ =
            EstimatorStatus::Degraded;

        if (!steeringUsable) {

            lastError_ =
                "Invalid or unsynchronized steering.";

        } else {

            lastError_ =
                "One or more wheel corrections "
                "were rejected or unavailable.";
        }
    }


    // The event was processed successfully.
    //
    // Individual corrections may still have
    // been rejected by innovation gating.

    return true;
}




// F1_STATE_ESTIMATOR_EVENT_ORCHESTRATION


// ==========================================
// Explicit simulation clock reset
// ==========================================

void StateEstimator::resetClock()
{
    if (configured_) {

        resetTemporalState();
    }
}


// ==========================================
// Publish estimated vehicle state
// ==========================================

bool StateEstimator::publishOutput(
    double timestamp)
{
    if (!configured_ ||
        !filter_.isInitialized() ||
        status_ == EstimatorStatus::Faulted) {

        return false;
    }

    const auto& currentState =
        filter_.state();

    const double tolerance =
        config_.timing.timestampTolerance;


    // Never publish an old EKF state
    // using a newer measurement timestamp.

    if (!timestampsMatch(
            currentState.timestamp,
            timestamp
        )) {

        ++statistics_.timestampRejections;

        lastError_ =
            "Output timestamp does not match "
            "current EKF state.";

        return false;
    }


    // Validate state and covariance.

    if (!currentState.valid ||
        !currentState.allFinite()) {

        status_ =
            EstimatorStatus::Faulted;

        lastError_ =
            "Invalid EKF output state.";

        return false;
    }


    // Enforce output scheduling.

    if (timestamp + tolerance <
        nextOutputTime_) {

        return false;
    }


    // Prevent duplicate output timestamps.

    if (latestOutput_.valid &&
        timestamp <=
            latestOutput_.timestamp + tolerance) {

        return false;
    }


    // ======================================
    // Publish estimated state
    // ======================================

    latestOutput_ = currentState;

    latestOutput_.sequence =
        ++outputSequence_;

    outputUpdated_ = true;

    ++statistics_.outputCount;


    // Advance output schedule without
    // generating artificial catch-up outputs.

    const double outputPeriod =
        1.0 / config_.timing.outputFrequency;

    do {

        nextOutputTime_ += outputPeriod;

    } while (
        nextOutputTime_ <= timestamp + tolerance
    );

    return true;
}


// ==========================================
// Main asynchronous sensor event processing
// ==========================================

bool StateEstimator::update(
    const IMUData* imu,
    const WheelEncoderData* encoder,
    const SteeringData* steering)
{
    outputUpdated_ = false;


    // ======================================
    // Estimator availability
    // ======================================

    if (!configured_ ||
        !config_.enabled) {

        return false;
    }

    if (imu == nullptr &&
        encoder == nullptr &&
        steering == nullptr) {

        return false;
    }


    // A steering measurement alone cannot
    // perform wheel velocity correction.

    if (imu == nullptr &&
        encoder == nullptr) {

        ++statistics_.steeringSamplesReceived;

        ++statistics_.synchronizationFailures;

        lastError_ =
            "Steering event without wheel encoder.";

        return false;
    }


    // ======================================
    // Validate primary event timestamp
    // ======================================

    const double eventTimestamp =
        imu != nullptr
        ? imu->timestamp
        : encoder->timestamp;

    const double tolerance =
        config_.timing.timestampTolerance;

    if (!std::isfinite(eventTimestamp) ||
        eventTimestamp < 0.0) {

        ++statistics_.timestampRejections;

        lastError_ =
            "Invalid sensor event timestamp.";

        return false;
    }


    // ======================================
    // Validate grouped event timestamps
    // ======================================

    if (imu != nullptr &&
        encoder != nullptr &&
        !timestampsMatch(
            imu->timestamp,
            encoder->timestamp
        )) {

        ++statistics_.synchronizationFailures;

        lastError_ =
            "IMU and encoder belong to "
            "different acquisition events.";

        return false;
    }


    // ======================================
    // Reject delayed sensor events
    //
    // A delayed packet is NOT sufficient
    // evidence of a simulation clock reset.
    // ======================================

    if (lastEventTimestamp_ >= 0.0 &&
        eventTimestamp <
            lastEventTimestamp_ - tolerance) {

        ++statistics_.timestampRejections;

        lastError_ =
            "Delayed sensor event rejected.";

        return false;
    }


    // Faulted estimators require an explicit
    // reset or reinitialization.

    if (status_ == EstimatorStatus::Faulted) {

        return false;
    }


    // ======================================
    // Process IMU first
    // ======================================

    bool imuProcessed = false;

    if (imu != nullptr) {

        imuProcessed = processIMU(*imu);


        // If a valid new IMU measurement
        // cannot be processed, do not proceed
        // with correction using a stale state.

        if (!imuProcessed) {

            if (filter_.isInitialized() &&
                imu->valid &&
                imu->sequence > lastIMUSequence_ &&
                imu->timestamp >
                    lastIMUTimestamp_ + tolerance) {

                status_ =
                    EstimatorStatus::Faulted;

                lastError_ =
                    "Unable to propagate EKF "
                    "to new IMU event.";

                return false;
            }

            if (status_ ==
                EstimatorStatus::Faulted) {

                return false;
            }
        }
    }


    // ======================================
    // Process wheel encoder and steering
    // ======================================

    bool wheelProcessed = false;

    if (encoder != nullptr) {

        wheelProcessed =
            processWheelEncoders(
                *encoder,
                steering
            );
    }


    // ======================================
    // Preserve IMU failure health status
    // ======================================

    if (imu != nullptr &&
        !imuProcessed &&
        !makeIMUInput(*imu).valid &&
        filter_.isInitialized() &&
        status_ != EstimatorStatus::Faulted) {

        status_ =
            EstimatorStatus::Degraded;

        lastError_ =
            "Current IMU measurement invalid.";
    }


    // ======================================
    // Update temporal event tracking
    // ======================================

    if (imuProcessed ||
        wheelProcessed) {

        lastEventTimestamp_ =
            std::max(
                lastEventTimestamp_,
                eventTimestamp
            );
    }


    // ======================================
    // Publish only at processed wheel events
    // ======================================

    if (!wheelProcessed ||
        status_ == EstimatorStatus::Faulted) {

        return false;
    }

    return publishOutput(
        encoder->timestamp
    );
}


} // namespace estimation
