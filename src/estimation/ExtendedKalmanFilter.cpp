#include "ExtendedKalmanFilter.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>


namespace estimation {


// ==========================================
// Initialize EKF
// ==========================================

bool ExtendedKalmanFilter::initialize(
    const EKFConfig& config,
    double initialTimestamp,
    std::string& error)
{
    error.clear();

    if (!config.validate(error)) {

        return false;
    }

    if (!config.enabled) {

        error = "EKF is disabled in configuration.";

        return false;
    }

    if (!std::isfinite(initialTimestamp) ||
        initialTimestamp < 0.0) {

        error = "Invalid initial EKF timestamp.";

        return false;
    }


    // ======================================
    // Construct candidate initial state
    // ======================================

    EKFState candidate;

    candidate.timestamp = initialTimestamp;

    candidate.sequence = 0;

    candidate.valid = true;


    const auto& init = config.initialization;


    // ======================================
    // Initialize state vector
    // ======================================

    candidate.state(PositionX) = init.x;

    candidate.state(PositionY) = init.y;

    candidate.state(Yaw) =
        normalizeAngle(init.yaw);

    candidate.state(VelocityX) = init.vx;

    candidate.state(VelocityY) = init.vy;

    candidate.state(BiasAx) = init.biasAx;

    candidate.state(BiasAy) = init.biasAy;

    candidate.state(BiasGz) = init.biasGz;


    // ======================================
    // Initialize state covariance P
    // ======================================

    candidate.covariance.setZero();

    for (int i = 0; i < StateDimension; ++i) {

        candidate.covariance(i, i) =
            config.initialCovariance[i];
    }


    // ======================================
    // Numerical validation
    // ======================================

    if (!candidate.allFinite()) {

        error =
            "Initial EKF state contains non-finite values.";

        return false;
    }

    if (!covarianceValid(candidate.covariance)) {

        error = "Invalid initial EKF covariance.";

        return false;
    }


    // ======================================
    // Apply valid configuration
    // ======================================

    config_ = config;

    state_ = std::move(candidate);

    statistics_ = EKFStatistics{};

    lastMeasurementDiagnostics_ =
        EKFMeasurementDiagnostics{};

    initialized_ = true;

    return true;
}


// ==========================================
// Reset EKF
// ==========================================

void ExtendedKalmanFilter::reset()
{
    config_ = EKFConfig{};

    state_ = EKFState{};

    statistics_ = EKFStatistics{};

    lastMeasurementDiagnostics_ =
        EKFMeasurementDiagnostics{};

    initialized_ = false;
}


// ==========================================
// Normalize heading to [-pi, pi)
// ==========================================

double ExtendedKalmanFilter::normalizeAngle(
    double angle)
{
    if (!std::isfinite(angle)) {

        return std::numeric_limits<double>
            ::quiet_NaN();
    }

    constexpr double Pi =
        3.14159265358979323846;

    constexpr double TwoPi =
        2.0 * Pi;

    double normalized =
        std::remainder(angle, TwoPi);

    if (normalized >= Pi) {

        normalized -= TwoPi;
    }

    if (normalized < -Pi) {

        normalized += TwoPi;
    }

    return normalized;
}


// ==========================================
// Covariance symmetrization
// ==========================================

void ExtendedKalmanFilter::symmetrizeCovariance(
    StateMatrix& covariance)
{
    covariance =
        (0.5 *
         (covariance + covariance.transpose()))
            .eval();
}


// ==========================================
// Covariance validation
// ==========================================

bool ExtendedKalmanFilter::covarianceValid(
    const StateMatrix& covariance)
{
    if (!covariance.allFinite()) {

        return false;
    }

    if (!covariance.isApprox(
            covariance.transpose(), 1e-10)) {

        return false;
    }

    Eigen::LLT<StateMatrix> decomposition(
        covariance
    );

    return decomposition.info() ==
        Eigen::Success;
}


// ==========================================
// Timestamp comparison
// ==========================================

bool ExtendedKalmanFilter::timestampsMatch(
    double first,
    double second) const
{
    if (!std::isfinite(first) ||
        !std::isfinite(second)) {

        return false;
    }

    return std::abs(first - second) <=
        config_.timing.timestampTolerance;
}


// ==========================================
// Nonlinear state transition
//
// x_next = f(x, u, dt)
//
// First-order Euler integration.
// ==========================================

StateVector ExtendedKalmanFilter::transitionModel(
    const StateVector& state,
    const EKFIMUInput& input,
    double dt)
{
    const double psi = state(Yaw);

    const double vx = state(VelocityX);

    const double vy = state(VelocityY);


    // ======================================
    // Bias-corrected IMU measurements
    // ======================================

    const double ax =
        input.ax - state(BiasAx);

    const double ay =
        input.ay - state(BiasAy);

    const double r =
        input.gz - state(BiasGz);


    const double c = std::cos(psi);

    const double s = std::sin(psi);


    // ======================================
    // State derivatives
    // ======================================

    const double xDot =
        vx * c - vy * s;

    const double yDot =
        vx * s + vy * c;

    const double yawDot = r;

    const double vxDot =
        ax + r * vy;

    const double vyDot =
        ay - r * vx;


    // ======================================
    // Discrete state propagation
    // ======================================

    StateVector next = state;

    next(PositionX) += xDot * dt;

    next(PositionY) += yDot * dt;

    next(Yaw) =
        normalizeAngle(
            psi + yawDot * dt
        );

    next(VelocityX) += vxDot * dt;

    next(VelocityY) += vyDot * dt;


    // IMU biases remain unchanged in
    // the deterministic prediction.
    //
    // Their uncertainty is propagated
    // through the process covariance Q.

    return next;
}


// ==========================================
// Prediction Jacobian
//
// F = df / dx
// ==========================================

StateMatrix ExtendedKalmanFilter::transitionJacobian(
    const StateVector& state,
    const EKFIMUInput& input,
    double dt)
{
    const double psi = state(Yaw);

    const double vx = state(VelocityX);

    const double vy = state(VelocityY);

    const double r =
        input.gz - state(BiasGz);

    const double c = std::cos(psi);

    const double s = std::sin(psi);


    // ======================================
    // Initialize F as identity
    // ======================================

    StateMatrix F =
        StateMatrix::Identity();


    // ======================================
    // Position X derivatives
    // ======================================

    F(PositionX, Yaw) =
        (-vx * s - vy * c) * dt;

    F(PositionX, VelocityX) =
        c * dt;

    F(PositionX, VelocityY) =
        -s * dt;


    // ======================================
    // Position Y derivatives
    // ======================================

    F(PositionY, Yaw) =
        (vx * c - vy * s) * dt;

    F(PositionY, VelocityX) =
        s * dt;

    F(PositionY, VelocityY) =
        c * dt;


    // ======================================
    // Heading derivative
    // ======================================

    F(Yaw, BiasGz) = -dt;


    // ======================================
    // Longitudinal velocity derivatives
    // ======================================

    F(VelocityX, VelocityY) =
        r * dt;

    F(VelocityX, BiasAx) =
        -dt;

    F(VelocityX, BiasGz) =
        -vy * dt;


    // ======================================
    // Lateral velocity derivatives
    // ======================================

    F(VelocityY, VelocityX) =
        -r * dt;

    F(VelocityY, BiasAy) =
        -dt;

    F(VelocityY, BiasGz) =
        vx * dt;


    return F;
}




// ==========================================
// Discrete process noise covariance
//
// Q = integral(Phi * G * Sw * G^T * Phi^T)
//
// Local linearization:
// Phi(tau) approximately I + A * tau
// ==========================================

StateMatrix ExtendedKalmanFilter::processCovariance(
    const StateVector& state,
    const EKFIMUInput& input,
    double dt) const
{
    constexpr int NoiseDimension = 6;

    using NoiseMapping =
        Eigen::Matrix<
            double,
            StateDimension,
            NoiseDimension
        >;

    using NoiseMatrix =
        Eigen::Matrix<
            double,
            NoiseDimension,
            NoiseDimension
        >;


    // ======================================
    // 1. Validate prediction interval
    // ======================================

    if (!std::isfinite(dt) || dt <= 0.0) {

        return StateMatrix::Constant(
            std::numeric_limits<double>::quiet_NaN()
        );
    }


    // ======================================
    // 2. Current body-frame velocities
    // ======================================

    const double vx = state(VelocityX);

    const double vy = state(VelocityY);


    // ======================================
    // 3. Noise mapping matrix G
    // ======================================

    NoiseMapping G =
        NoiseMapping::Zero();


    // Accelerometer X noise.

    G(VelocityX, 0) = 1.0;


    // Accelerometer Y noise.

    G(VelocityY, 1) = 1.0;


    // Gyroscope Z noise.
    //
    // Affects heading and both
    // body-frame velocity components.

    G(Yaw, 2) = 1.0;

    G(VelocityX, 2) = vy;

    G(VelocityY, 2) = -vx;


    // IMU bias random walks.

    G(BiasAx, 3) = 1.0;

    G(BiasAy, 4) = 1.0;

    G(BiasGz, 5) = 1.0;


    // ======================================
    // 4. Noise intensity matrix Sw
    // ======================================

    NoiseMatrix Sw =
        NoiseMatrix::Zero();

    const auto& noise =
        config_.processNoise;


    // Convert nominal per-sample IMU
    // variance to approximate continuous
    // white-noise intensity.

    const double imuPeriod =
        1.0 / config_.timing.predictionFrequency;


    Sw(0, 0) =
        noise.accelerationXVariance *
        imuPeriod;

    Sw(1, 1) =
        noise.accelerationYVariance *
        imuPeriod;

    Sw(2, 2) =
        noise.gyroscopeZVariance *
        imuPeriod;


    // Bias parameters are already
    // continuous-time random-walk PSDs.

    Sw(3, 3) =
        noise.accelerometerBiasPSD;

    Sw(4, 4) =
        noise.accelerometerBiasPSD;

    Sw(5, 5) =
        noise.gyroscopeBiasPSD;


    // ======================================
    // 5. Continuous covariance intensity
    // ======================================

    const StateMatrix L =
        G * Sw * G.transpose();


    // ======================================
    // 6. Continuous transition Jacobian
    // ======================================

    const StateMatrix F =
        transitionJacobian(
            state,
            input,
            dt
        );

    const StateMatrix A =
        (F - StateMatrix::Identity()) / dt;


    // ======================================
    // 7. Discrete process covariance
    // ======================================

    const double dt2 = dt * dt;

    const double dt3 = dt2 * dt;


    const StateMatrix AL = A * L;


    StateMatrix Q =
        L * dt

        + (AL + AL.transpose()) *
            (0.5 * dt2)

        + (AL * A.transpose()) *
            (dt3 / 3.0);


    // ======================================
    // 8. Preserve covariance symmetry
    // ======================================

    symmetrizeCovariance(Q);

    return Q;
}




// ==========================================
// Complete EKF prediction
//
// x_predicted = f(x, u, dt)
//
// P_predicted = F * P * F^T + Q
// ==========================================

bool ExtendedKalmanFilter::predict(
    const EKFIMUInput& input,
    double targetTimestamp)
{
    // ======================================
    // 1. Failure handling
    // ======================================

    auto fail = [&](bool timestampError,
                    bool numericalError) {

        ++statistics_.failedPredictions;

        if (timestampError) {

            ++statistics_.timestampRejections;
        }

        if (numericalError) {

            ++statistics_.numericalFailures;
        }

        return false;
    };


    // ======================================
    // 2. Validate filter lifecycle
    // ======================================

    if (!initialized_ || !state_.valid) {

        return fail(false, false);
    }


    // ======================================
    // 3. Validate IMU input
    // ======================================

    if (!input.valid || !input.allFinite()) {

        return fail(false, false);
    }


    // ======================================
    // 4. Validate timestamps
    // ======================================

    if (!std::isfinite(targetTimestamp) ||
        targetTimestamp < 0.0 ||
        input.timestamp < 0.0) {

        return fail(true, false);
    }

    const double tolerance =
        config_.timing.timestampTolerance;

    const double dt =
        targetTimestamp - state_.timestamp;

    const double maxDt =
        config_.timing.maxPredictionDt;


    // Reject backwards propagation.

    if (!std::isfinite(dt) ||
        dt < -tolerance) {

        return fail(true, false);
    }


    // IMU input must be available at
    // the beginning of propagation.

    if (input.timestamp >
        state_.timestamp + tolerance) {

        return fail(true, false);
    }


    // Reject excessively old IMU input.

    const double inputAge =
        targetTimestamp - input.timestamp;

    if (!std::isfinite(inputAge) ||
        inputAge > maxDt + tolerance) {

        return fail(true, false);
    }


    // Same timestamp: no propagation needed.

    if (std::abs(dt) <= tolerance) {

        return true;
    }


    // Reject excessively large prediction steps.

    if (dt > maxDt + tolerance) {

        return fail(true, false);
    }


    // ======================================
    // 5. Validate previous state
    // ======================================

    if (!state_.allFinite()) {

        return fail(false, true);
    }


    const StateVector& previousState =
        state_.state;

    const StateMatrix& previousCovariance =
        state_.covariance;


    // ======================================
    // 6. Calculate transition Jacobian F
    // ======================================

    const StateMatrix F =
        transitionJacobian(
            previousState,
            input,
            dt
        );


    // ======================================
    // 7. Calculate process covariance Q
    // ======================================

    const StateMatrix Q =
        processCovariance(
            previousState,
            input,
            dt
        );


    // ======================================
    // 8. Validate prediction matrices
    // ======================================

    if (!F.allFinite() ||
        !Q.allFinite()) {

        return fail(false, true);
    }


    // ======================================
    // 9. Nonlinear state prediction
    // ======================================

    EKFState candidate = state_;

    candidate.state =
        transitionModel(
            previousState,
            input,
            dt
        );


    // ======================================
    // 10. Covariance prediction
    //
    // P = F * P * F^T + Q
    // ======================================

    candidate.covariance =
        F *
        previousCovariance *
        F.transpose()
        + Q;


    // ======================================
    // 11. Preserve numerical symmetry
    // ======================================

    symmetrizeCovariance(
        candidate.covariance
    );


    // ======================================
    // 12. Update state metadata
    // ======================================

    candidate.timestamp =
        targetTimestamp;

    candidate.sequence =
        state_.sequence + 1;

    candidate.valid = true;


    // ======================================
    // 13. Validate predicted state
    // ======================================

    if (!candidate.allFinite()) {

        return fail(false, true);
    }


    // Validate positive-definite covariance.

    if (!covarianceValid(
            candidate.covariance)) {

        return fail(false, true);
    }


    // ======================================
    // 14. Commit successful prediction
    // ======================================

    state_ = std::move(candidate);

    ++statistics_.predictionCount;

    return true;
}




// ==========================================
// Nonlinear wheel measurement model
//
// h(x) =
// (vx - r * py) * cos(delta)
// +
// (vy + r * px) * sin(delta)
//
// r = measuredGz - biasGz
// ==========================================

double ExtendedKalmanFilter::wheelMeasurementModel(
    const StateVector& state,
    const EKFWheelObservation& observation,
    double measuredGz)
{
    // ======================================
    // 1. Estimated vehicle velocity
    // ======================================

    const double vx =
        state(VelocityX);

    const double vy =
        state(VelocityY);


    // ======================================
    // 2. Bias-corrected yaw rate
    // ======================================

    const double r =
        measuredGz - state(BiasGz);


    // ======================================
    // 3. Wheel geometry
    // ======================================

    const double px =
        observation.positionX;

    const double py =
        observation.positionY;


    // ======================================
    // 4. Measured wheel steering angle
    // ======================================

    const double delta =
        observation.steeringAngle;

    const double c =
        std::cos(delta);

    const double s =
        std::sin(delta);


    // ======================================
    // 5. Local wheel-centre velocity
    // ======================================

    const double localVx =
        vx - r * py;

    const double localVy =
        vy + r * px;


    // ======================================
    // 6. Projection onto rolling direction
    // ======================================

    const double predictedVelocity =
        localVx * c +
        localVy * s;


    return predictedVelocity;
}


// ==========================================
// Analytical wheel measurement Jacobian
//
// H = dh / dx
//
// Dimensions: 1 x 8
// ==========================================

MeasurementJacobian
ExtendedKalmanFilter::wheelMeasurementJacobian(
    const EKFWheelObservation& observation)
{
    // ======================================
    // 1. Wheel geometry
    // ======================================

    const double px =
        observation.positionX;

    const double py =
        observation.positionY;


    // ======================================
    // 2. Wheel steering angle
    // ======================================

    const double delta =
        observation.steeringAngle;

    const double c =
        std::cos(delta);

    const double s =
        std::sin(delta);


    // ======================================
    // 3. Initialize measurement Jacobian
    // ======================================

    MeasurementJacobian H =
        MeasurementJacobian::Zero();


    // ======================================
    // 4. Longitudinal velocity derivative
    // ======================================

    H(VelocityX) = c;


    // ======================================
    // 5. Lateral velocity derivative
    // ======================================

    H(VelocityY) = s;


    // ======================================
    // 6. Gyroscope bias derivative
    //
    // r = measuredGz - biasGz
    //
    // dh / dbiasGz =
    // py * cos(delta) - px * sin(delta)
    // ======================================

    H(BiasGz) =
        py * c - px * s;


    return H;
}




// ==========================================
// Scalar wheel measurement correction
//
// Innovation gating
// Kalman gain calculation
// State correction
// Joseph-form covariance correction
// ==========================================

bool ExtendedKalmanFilter::correctWheel(
    const EKFWheelObservation& observation,
    double measuredGz)
{
    ++statistics_.correctionAttempts;


    // ======================================
    // 1. Initialize measurement diagnostics
    // ======================================

    lastMeasurementDiagnostics_ =
        EKFMeasurementDiagnostics{};

    auto& diagnostics =
        lastMeasurementDiagnostics_;

    diagnostics.timestamp =
        observation.timestamp;

    diagnostics.wheelIndex =
        observation.wheelIndex;

    diagnostics.measuredVelocity =
        observation.velocity;


    // ======================================
    // 2. Validate filter lifecycle
    // ======================================

    if (!initialized_ || !state_.valid) {

        ++statistics_.invalidMeasurements;

        ++statistics_.rejectedCorrections;

        return false;
    }


    // ======================================
    // 3. Validate observation
    // ======================================

    if (!observation.valid ||
        !observation.allFinite() ||
        !std::isfinite(measuredGz)) {

        ++statistics_.invalidMeasurements;

        ++statistics_.rejectedCorrections;

        return false;
    }


    const std::size_t wheelIndex =
        observation.wheelIndex;


    // ======================================
    // 4. Check configured wheel selection
    // ======================================

    if (!config_.wheelEncoders.enabled ||
        !config_.wheelEncoders.active[wheelIndex]) {

        ++statistics_.disabledMeasurements;

        ++statistics_.rejectedCorrections;

        return false;
    }


    // ======================================
    // 5. Validate observation timestamp
    // ======================================

    if (observation.timestamp < 0.0 ||
        !timestampsMatch(
            observation.timestamp,
            state_.timestamp)) {

        ++statistics_.timestampRejections;

        ++statistics_.rejectedCorrections;

        return false;
    }


    // ======================================
    // 6. Numerical failure handling
    // ======================================

    auto numericalFailure = [&]() {

        ++statistics_.numericalFailures;

        ++statistics_.rejectedCorrections;

        return false;
    };


    if (!state_.allFinite()) {

        return numericalFailure();
    }


    // ======================================
    // 7. Calculate predicted measurement
    //
    // z_predicted = h(x)
    // ======================================

    const double predictedVelocity =
        wheelMeasurementModel(
            state_.state,
            observation,
            measuredGz
        );


    // ======================================
    // 8. Calculate measurement Jacobian
    //
    // H = dh / dx
    // ======================================

    const MeasurementJacobian H =
        wheelMeasurementJacobian(
            observation
        );


    if (!std::isfinite(predictedVelocity) ||
        !H.allFinite()) {

        return numericalFailure();
    }


    // ======================================
    // 9. Calculate effective measurement R
    // ======================================

    const double wheelVariance =
        config_.measurementNoise
            .wheelVariance[wheelIndex];


    // Sensitivity to raw gyro measurement
    // is the negative of sensitivity to
    // gyroscope bias.

    const double gyroSensitivity =
        -H(BiasGz);


    const double gyroVarianceContribution =
        gyroSensitivity *
        gyroSensitivity *
        config_.processNoise.gyroscopeZVariance;


    const double R =
        wheelVariance +
        gyroVarianceContribution;


    if (!std::isfinite(R) || R <= 0.0) {

        return numericalFailure();
    }


    // ======================================
    // 10. Calculate innovation
    //
    // innovation = z - h(x)
    // ======================================

    const double innovation =
        observation.velocity -
        predictedVelocity;


    // ======================================
    // 11. Innovation covariance
    //
    // S = H * P * H^T + R
    // ======================================

    const KalmanGain PHt =
        state_.covariance *
        H.transpose();


    const double S =
        (H * PHt)(0, 0) + R;


    if (!std::isfinite(innovation) ||
        !std::isfinite(S) ||
        S <= 0.0 ||
        !PHt.allFinite()) {

        return numericalFailure();
    }


    // ======================================
    // 12. Normalized Innovation Squared
    //
    // NIS = innovation^2 / S
    // ======================================

    const double normalizedInnovation =
        innovation / std::sqrt(S);


    const double nis =
        normalizedInnovation *
        normalizedInnovation;


    if (!std::isfinite(nis)) {

        return numericalFailure();
    }


    // ======================================
    // 13. Store measurement diagnostics
    // ======================================

    diagnostics.predictedVelocity =
        predictedVelocity;

    diagnostics.innovation =
        innovation;

    diagnostics.innovationVariance = S;

    diagnostics.measurementVariance = R;

    diagnostics.nis = nis;

    diagnostics.valid = true;


    // ======================================
    // 14. Innovation gating
    // ======================================

    if (config_.innovationGating.enabled &&
        nis >
        config_.innovationGating.nisThreshold) {

        diagnostics.rejectedByGating = true;

        ++statistics_.gatedCorrections;

        ++statistics_.rejectedCorrections;

        return false;
    }


    // ======================================
    // 15. Calculate Kalman gain
    //
    // K = P * H^T / S
    // ======================================

    const KalmanGain K =
        PHt / S;


    if (!K.allFinite()) {

        return numericalFailure();
    }


    // ======================================
    // 16. Candidate corrected state
    // ======================================

    EKFState candidate = state_;


    // x_corrected = x_predicted + K * nu

    candidate.state =
        state_.state +
        K * innovation;


    // Normalize heading after correction.

    candidate.state(Yaw) =
        normalizeAngle(
            candidate.state(Yaw)
        );


    // ======================================
    // 17. Joseph covariance correction
    //
    // P = (I-KH) P (I-KH)^T + KRK^T
    // ======================================

    const StateMatrix I =
        StateMatrix::Identity();


    const StateMatrix IKH =
        I - K * H;


    candidate.covariance =
        IKH *
        state_.covariance *
        IKH.transpose()

        + R * K * K.transpose();


    // ======================================
    // 18. Preserve numerical symmetry
    // ======================================

    symmetrizeCovariance(
        candidate.covariance
    );


    // ======================================
    // 19. Update metadata
    //
    // Correction does not advance time.
    // ======================================

    candidate.sequence =
        state_.sequence + 1;

    candidate.valid = true;


    // ======================================
    // 20. Validate corrected state
    // ======================================

    if (!candidate.allFinite() ||
        !covarianceValid(
            candidate.covariance)) {

        return numericalFailure();
    }


    // ======================================
    // 21. Commit successful correction
    // ======================================

    state_ = std::move(candidate);


    diagnostics.accepted = true;

    ++statistics_.acceptedCorrections;


    return true;
}


} // namespace estimation
