#include "../estimation/LiveEKFIntegration.h"

#include "../sensors/WheelEncoderRecorder.h"
#include "../sensors/WheelEncoderHistoryBuffer.h"
#include <chrono>
#include "studio/ux/plugin.h"
#include "imgui.h"
#include "implot.h"
#include <atomic>
#include "controllers/PurePursuit.h"
#include "controllers/MPCController.h"
#include "controllers/DynamicMPCController.h"
#include "sensors/SensorManager.h"
#include "sensors/IMURecorder.h"
#include "sensors/IMUHistoryBuffer.h"
#include <chrono>
#include <mutex>
#include "models/LongitudinalControlAdapter.h"
#include "controllers/ControllerManager.h"
#include "telemetry/LapTracker.h"
#include <algorithm>
#include <cmath>
#include <memory>
#include <exception>
#include <cstddef>
#include <fstream>
#include <iomanip>
#include <limits>
#include "visualization/LiDARVisualizer.h"
#include "visualization/LiDARVisualizationBridge.h"
#include <mujoco/mujoco.h>
#include <cstdio>
#include "visualization/LiDARVisualizer.h"
#include "visualization/LiDARVisualizationBridge.h"
#include "perception/LiDARPerception.h"

namespace {

struct F1RacingPlugin {
    int chassisId = -1;
    bool modelReady = false;
    std::atomic<bool> autonomousMode{true};
    std::atomic<double> manualSteering{0.0};
    std::atomic<double> manualTorque{0.0};
    std::atomic<bool> steeringTestMode{false};
    std::atomic<double> steeringTestStart{0.0};
    int chassisDofAdr = -1;
    int steeringFL = -1;
    int steeringFR = -1;
    int steerFLQposAdr = -1;
    int steerFRQposAdr = -1;
    int steerFLDofAdr = -1;
    int steerFRDofAdr = -1;
    // Model GEOM IDs used to isolate front-tyre / ground contact only.
    int groundGeomId = -1;
    int frontLeftCollisionGeomId = -1;
    int frontRightCollisionGeomId = -1;
    int motorRL = -1;
    int motorRR = -1;
    // DYNAMIC_MPC_INTEGRATION_INSTALLED
    std::mutex controllerMutex;
    ControllerManager controllerManager;

    // IMU sensor acquisition.
    SensorManager sensorManager;
    // CPU-side LiDAR point-cloud visualization.
    LiDARVisualizer lidarVisualizer;

    LiDARPerception lidarPerception;

    double perceptionLastLogTime = -1.0;

    // F1_LIVE_EKF_INTEGRATION
    estimation::LiveEKFIntegration liveEKF;

    IMURecorder imuRecorder;

    IMUHistoryBuffer imuHistory;

    IMUHistoryBuffer::Snapshot imuPlotSnapshot;

    GroundTruthData imuGroundTruth;

    GroundTruthData latestIMUGroundTruth;

    int chassisQposAdr = -1;
    int rearLeftCollisionGeomId = -1;
    int rearRightCollisionGeomId = -1;

    bool imuRecordingError = false;

    std::uint64_t imuRecordingSession = 0;

    double imuRecordingStartTime = 0.0;

    double imuStepTimestamp = -1.0;
    double imuSampleInterval = 0.0;
    double imuPreviousTimestamp = -1.0;
    double imuLastLogTime = -1.0;
    bool imuStepPending = false;

    // WHEEL_ENCODER_TELEMETRY_INSTALLED
    double encoderSampleInterval = 0.0;
    double encoderPreviousTimestamp = -1.0;
    double encoderLastLogTime = -1.0;

    GroundTruthData latestEncoderGroundTruth;

    // WHEEL_ENCODER_SHARED_DIAGNOSTICS
    WheelEncoderDiagnosticsData latestEncoderDiagnostics;

    // WHEEL_ENCODER_LIVE_GRAPHS_INSTALLED

    WheelEncoderHistoryBuffer encoderHistory;

    WheelEncoderHistoryBuffer::Snapshot
        encoderPlotSnapshot;

    // WHEEL_ENCODER_RECORDING_INSTALLED
    WheelEncoderRecorder wheelEncoderRecorder;

    bool encoderRecordingError = false;

    std::uint64_t encoderRecordingSession = 0;

    double encoderRecordingStartTime = 0.0;

    PurePursuit* startupController = nullptr;

    bool dynamicEngaged = false;
    bool dynamicFault = false;
    bool dynamicWasActive = false;

    double lastDynamicTime = -1.0;

    static constexpr double dynamicEntrySpeed = 3.5;
    static constexpr double dynamicExitSpeed = 3.2;
    std::unique_ptr<LapTracker> lapTracker;
    double currentSpeed = 0.0;
    double currentCTE = 0.0;
    double simulationTime = 0.0;
    double lastSteeringLogTime = -1.0;

    // Diagnostic-only steering capture. File path is relative to Studio's
    // current working directory; no controller or actuator settings change.
    static constexpr double kSteeringSamplePeriod = 0.01;   // 100 Hz
    static constexpr double kSteeringCaptureSeconds = 75.0;
    std::ofstream steeringCsv;
    double steeringCsvStartTime = -1.0;
    double steeringCsvNextTime = -1.0;
    double steeringCsvNextFlush = -1.0;
    double previousPostStepTime = -1.0;
    bool steeringCsvFinished = false;
    std::size_t steeringCsvRows = 0;
    // Diagnostic only: track which controller owns the CSV capture.
    // -1 = inactive, 0 = MPC, 1 = Pure Pursuit.
    int steeringCaptureKind = -1;

    // Manual steering step-response diagnostics only.
    std::ofstream stepCsv;
    double stepCsvStart = -1.0;
    double stepCsvNext = -1.0;
    double stepCsvLastFlush = -1.0;
    bool stepCsvFinished = false;

    void ResetStepCsv() {
        if (stepCsv.is_open()) {
            stepCsv.flush();
            stepCsv.close();
        }
        stepCsvStart = -1.0;
        stepCsvNext = -1.0;
        stepCsvLastFlush = -1.0;
        stepCsvFinished = false;
    }

    void ResetSteeringCsv() {
        if (steeringCsv.is_open()) {
            steeringCsv.flush();
            steeringCsv.close();
        }
        steeringCsvStartTime = -1.0;
        steeringCsvNextTime = -1.0;
        steeringCsvNextFlush = -1.0;
        steeringCsvFinished = false;
        steeringCsvRows = 0;
    }

    struct WheelGroundContactStats {
        int contacts = 0;         // Existing metric: active ground constraints
        int detectedContacts = 0; // All generated ground contacts, including inactive
        double minContactDistanceM = std::numeric_limits<double>::quiet_NaN();
        double normalForceN = 0.0;
        double sumTangentialMagnitudeN = 0.0;
    };

    // Minimum world Z for an oriented ellipsoid's support surface.
    // The collision geom is an ellipsoid in the current F1 model.
    double EllipsoidLowestZ(const mjModel* model, const mjData* data,
                            int geomId) const {
        if (model->geom_type[geomId] != mjGEOM_ELLIPSOID) {
            return std::numeric_limits<double>::quiet_NaN();
        }
        const mjtNum* R = data->geom_xmat + 9 * geomId;
        const mjtNum* radii = model->geom_size + 3 * geomId;
        const double verticalRadius = std::sqrt(
            std::pow(R[6] * radii[0], 2) +
            std::pow(R[7] * radii[1], 2) +
            std::pow(R[8] * radii[2], 2));
        return data->geom_xpos[3 * geomId + 2] - verticalRadius;
    }

    void InitializeLiDARPerception()
    {
        lidarPerception.reset();

        perceptionLastLogTime = -1.0;

        if (!sensorManager.lidarAvailable()) {

            std::printf(
                "[F1 PERCEPTION] LiDAR unavailable\n"
            );

            return;
        }

        PerceptionConfig config;

        // ROI boundaries in sensor coordinates.

        config.roi.minX = -20.0f;
        config.roi.maxX = 100.0f;

        config.roi.minY = -20.0f;
        config.roi.maxY = 20.0f;

        config.roi.minZ = -3.0f;
        config.roi.maxZ = 5.0f;

        // Voxel dimensions in metres.

        config.voxel.leafSizeX = 0.2f;
        config.voxel.leafSizeY = 0.2f;
        config.voxel.leafSizeZ = 0.2f;

        // Ground segmentation configuration.
        config.ground.distanceThreshold = 0.10;
        config.ground.maxIterations = 100;
        config.ground.probability = 0.99;
        config.ground.maxGroundAngleDeg = 10.0;
        config.ground.minGroundPoints = 100;
        config.ground.minGroundRatio = 0.20;
        config.ground.minGroundHeight = -2.0;
        config.ground.maxGroundHeight = -0.3;
        const bool initialized =
            lidarPerception.initialize(config);

        std::printf(
            "[F1 PERCEPTION] Initialization: %s\n",
            initialized ? "SUCCESS" : "FAILED"
        );
    }

    void ProcessLiDARPerception(
        const LiDARData& lidarData)
    {
        if (!sensorManager.lidarAvailable() ||
            !lidarPerception.isInitialized()) {

            return;
        }

        if (!lidarPerception.process(lidarData)) {

            std::fprintf(
                stderr,
                "[F1 PERCEPTION] Processing failed\n"
            );

            return;
        }

        const auto& stats =
            lidarPerception.statistics();

        if (perceptionLastLogTime < 0.0 ||
            stats.timestamp - perceptionLastLogTime
                >= 1.0 - 1e-9) {

            std::printf(
                "[F1 PERCEPTION] "
                "t=%.3f seq=%llu "
                "input=%zu "
                "converted=%zu "
                "roi=%zu "
                "voxel=%zu "
                "ground=%zu "
                "non_ground=%zu "
                "ground_ratio=%.2f%% "
                "ground_detected=%d "
                "conversion=%.3fms "
                "roi_time=%.3fms "
                "voxel_time=%.3fms "
                "ground_time=%.3fms "
                "total=%.3fms\n",

                stats.timestamp,

                static_cast<unsigned long long>(
                    stats.sequence
                ),

                stats.inputPoints,
                stats.convertedPoints,
                stats.roiPoints,
                stats.voxelPoints,
                stats.groundPoints,
                stats.nonGroundPoints,

                stats.groundPercentage,

                stats.groundDetected ? 1 : 0,

                stats.conversionTimeMs,
                stats.roiTimeMs,
                stats.voxelTimeMs,
                stats.groundTimeMs,
                stats.totalTimeMs
            );

            perceptionLastLogTime =
                stats.timestamp;
        }
    }
    
    void RecordSteering100Hz(const mjModel* model, const mjData* data, const char* csvFilename) {
        if (steeringCsvFinished ||
            steerFLQposAdr < 0 || steerFRQposAdr < 0 ||
            steerFLDofAdr < 0 || steerFRDofAdr < 0 ||
            steeringFL < 0 || steeringFR < 0) {
            return;
        }

        // Do not silently write zero force if the loaded model lacks
        // the geometry we intend to monitor.
        if (groundGeomId < 0 || frontLeftCollisionGeomId < 0 ||
            frontRightCollisionGeomId < 0) {
            std::fprintf(stderr,
                "[F1 STEERING CSV] Missing ground / front-wheel collision geom; "
                "contact capture disabled\n");
            steeringCsvFinished = true;
            return;
        }

        // Begin recording for the selected autonomous controller only.
        // Never capture the stationary manual steering response test.
        if (steeringCsvStartTime < 0.0) {
            steeringCsv.open(csvFilename, std::ios::out | std::ios::trunc);
            if (!steeringCsv.is_open()) {
                std::fprintf(stderr,
                    "[F1 STEERING CSV] Could not open %s\n", csvFilename);
                steeringCsvFinished = true;
                return;
            }

            steeringCsv << std::fixed << std::setprecision(6);
            steeringCsv <<
                "elapsed_s,simulation_time_s,"
                "chassis_x_m,chassis_y_m,track_CTE_m,"
                "chassis_roll_rad,chassis_pitch_rad,"
                "chassis_angular_velocity_x_rad_s,"
                "chassis_angular_velocity_y_rad_s,"
                "chassis_angular_velocity_z_rad_s,"
                "FL_cmd_rad,FR_cmd_rad,"
                "FL_actual_rad,FR_actual_rad,FL_error_rad,FR_error_rad,"
                "FL_velocity_rad_s,FR_velocity_rad_s,"
                "FL_actuator_force_Nm,FR_actuator_force_Nm,"
                "FL_minus_FR_rad,"
                "FL_ground_contact_count,FR_ground_contact_count,"
                "FL_ground_normal_sum_N,FR_ground_normal_sum_N,"
                "FL_ground_tangent_magnitude_sum_N,"
                "FR_ground_tangent_magnitude_sum_N,"
                "chassis_z_m,chassis_vertical_velocity_m_s,"
                "FL_wheel_center_z_m,FR_wheel_center_z_m,"
                "FL_wheel_lowest_z_m,FR_wheel_lowest_z_m,"
                "FL_wheel_clearance_m,FR_wheel_clearance_m,"
                "FL_ground_detected_contact_count,FR_ground_detected_contact_count,"
                "FL_ground_min_contact_dist_m,FR_ground_min_contact_dist_m\n";
            steeringCsvStartTime = data->time;
            steeringCsvNextTime = data->time;
            steeringCsvNextFlush = data->time + 1.0;
            std::printf("[F1 STEERING CSV] START file=%s "
                        "target_rate_hz=100 duration_s=75.0\n",
                        csvFilename);
        }

        if (data->time + 1e-8 < steeringCsvNextTime) return;

        const double elapsed = data->time - steeringCsvStartTime;
        const double flCommand = data->ctrl[steeringFL];
        const double frCommand = data->ctrl[steeringFR];
        const double flActual = data->qpos[steerFLQposAdr];
        const double frActual = data->qpos[steerFRQposAdr];

        WheelGroundContactStats flContact;
        WheelGroundContactStats frContact;

        // mj_contactForce returns force in the contact-local frame:
        // component 0 = normal, components 1 and 2 = tangential.
        // Read-only observation of the *already solved* physics step.
        for (int contactId = 0; contactId < data->ncon; ++contactId) {
            const mjContact& contact = data->contact[contactId];
            const bool flGround =
                (contact.geom[0] == groundGeomId &&
                 contact.geom[1] == frontLeftCollisionGeomId) ||
                (contact.geom[1] == groundGeomId &&
                 contact.geom[0] == frontLeftCollisionGeomId);

            const bool frGround =
                (contact.geom[0] == groundGeomId &&
                 contact.geom[1] == frontRightCollisionGeomId) ||
                (contact.geom[1] == groundGeomId &&
                 contact.geom[0] == frontRightCollisionGeomId);

            if (!flGround && !frGround) continue;

            WheelGroundContactStats& stats = flGround ? flContact : frContact;
            ++stats.detectedContacts;
            if (std::isnan(stats.minContactDistanceM) ||
                contact.dist < stats.minContactDistanceM) {
                stats.minContactDistanceM = contact.dist;
            }
            // The generated contact may lack an active solver constraint.
            // Keep the old active-contact count and force semantics unchanged.
            if (contact.efc_address < 0) continue;
            mjtNum contactWrench[6] = {};
            mj_contactForce(model, data, contactId, contactWrench);
            ++stats.contacts;
            stats.normalForceN += static_cast<double>(contactWrench[0]);
            stats.sumTangentialMagnitudeN += std::hypot(
                static_cast<double>(contactWrench[1]),
                static_cast<double>(contactWrench[2]));
        }

        // Read-only chassis state after the MuJoCo physics step.
        // xmat is a row-major local-to-world rotation matrix.
        const mjtNum* chassisPos = data->xpos + 3 * chassisId;
        const mjtNum* R = data->xmat + 9 * chassisId;
        const double roll = std::atan2(R[7], R[8]);
        const double pitch = std::atan2(-R[6], std::hypot(R[7], R[8]));

        // cvel[0..2] contains world-oriented angular velocity.
        const mjtNum* chassisVelocity = data->cvel + 6 * chassisId;

        const double groundZ = data->geom_xpos[3 * groundGeomId + 2];
        const double flCenterZ = data->geom_xpos[3 * frontLeftCollisionGeomId + 2];
        const double frCenterZ = data->geom_xpos[3 * frontRightCollisionGeomId + 2];
        const double flLowestZ = EllipsoidLowestZ(model, data, frontLeftCollisionGeomId);
        const double frLowestZ = EllipsoidLowestZ(model, data, frontRightCollisionGeomId);
        // Freejoint's first three qvel entries are global linear velocity.
        const double chassisVz = data->qvel[chassisDofAdr + 2];

        steeringCsv
            << elapsed << ',' << data->time << ','
            << chassisPos[0] << ',' << chassisPos[1] << ','
            << currentCTE << ','
            << roll << ',' << pitch << ','
            << chassisVelocity[0] << ','
            << chassisVelocity[1] << ','
            << chassisVelocity[2] << ','
            << flCommand << ',' << frCommand << ','
            << flActual << ',' << frActual << ','
            << flCommand - flActual << ',' << frCommand - frActual << ','
            << data->qvel[steerFLDofAdr] << ','
            << data->qvel[steerFRDofAdr] << ','
            << data->actuator_force[steeringFL] << ','
            << data->actuator_force[steeringFR] << ','
            << flActual - frActual << ','
            << flContact.contacts << ',' << frContact.contacts << ','
            << flContact.normalForceN << ',' << frContact.normalForceN << ','
            << flContact.sumTangentialMagnitudeN << ','
            << frContact.sumTangentialMagnitudeN << ','
            << chassisPos[2] << ',' << chassisVz << ','
            << flCenterZ << ',' << frCenterZ << ','
            << flLowestZ << ',' << frLowestZ << ','
            << flLowestZ - groundZ << ',' << frLowestZ - groundZ << ','
            << flContact.detectedContacts << ',' << frContact.detectedContacts << ','
            << flContact.minContactDistanceM << ','
            << frContact.minContactDistanceM << '\n';
        ++steeringCsvRows;

        // Move the next deadline forward. If the callback is slower than
        // 100 Hz, do not fabricate intermediate measurements.
        steeringCsvNextTime += kSteeringSamplePeriod;
        if (steeringCsvNextTime <= data->time + 1e-8) {
            steeringCsvNextTime = data->time + kSteeringSamplePeriod;
        }

        // Flush periodically so the data survives an unexpected Studio exit.
        if (data->time >= steeringCsvNextFlush) {
            steeringCsv.flush();
            steeringCsvNextFlush = data->time + 1.0;
        }

        if (elapsed + 1e-8 >= kSteeringCaptureSeconds) {
            steeringCsv.flush();
            steeringCsv.close();
            steeringCsvFinished = true;
            std::printf("[F1 STEERING CSV] COMPLETE rows=%zu "
                        "elapsed_s=%.3f file=%s\n",
                        steeringCsvRows, elapsed, csvFilename);
        }
    }


    void RecordSteeringStep(const mjModel* model,
                            const mjData* data) {
        (void)model;

        if (steerFLQposAdr < 0 || steerFRQposAdr < 0 ||
            steerFLDofAdr < 0 || steerFRDofAdr < 0 ||
            steeringFL < 0 || steeringFR < 0) {
            return;
        }

        const double start = steeringTestStart.load();
        const double elapsed = data->time - start;

        if (!std::isfinite(elapsed) || elapsed < 0.0) {
            return;
        }

        // A newly activated test starts a fresh recording.
        if (stepCsvStart != start) {
            ResetStepCsv();
            stepCsvStart = start;
        }

        if (stepCsvFinished) return;

        if (!stepCsv.is_open()) {
            stepCsv.open(
                "steering_step_test.csv",
                std::ios::out | std::ios::trunc
            );

            if (!stepCsv.is_open()) {
                std::fprintf(
                    stderr,
                    "[F1 STEP TEST] Cannot open CSV\\n"
                );
                stepCsvFinished = true;
                return;
            }

            stepCsv << std::fixed << std::setprecision(6);

            stepCsv
                << "elapsed_s,simulation_time_s,"
                << "FL_cmd_rad,FR_cmd_rad,"
                << "FL_actual_rad,FR_actual_rad,"
                << "FL_velocity_rad_s,FR_velocity_rad_s,"
                << "FL_force_Nm,FR_force_Nm\\n";

            stepCsvNext = data->time;
            stepCsvLastFlush = data->time;

            std::printf(
                "[F1 STEP TEST] START "
                "file=steering_step_test.csv\\n"
            );
        }

        if (data->time + 1e-8 < stepCsvNext) return;

        stepCsv
            << elapsed << ','
            << data->time << ','
            << data->ctrl[steeringFL] << ','
            << data->ctrl[steeringFR] << ','
            << data->qpos[steerFLQposAdr] << ','
            << data->qpos[steerFRQposAdr] << ','
            << data->qvel[steerFLDofAdr] << ','
            << data->qvel[steerFRDofAdr] << ','
            << data->actuator_force[steeringFL] << ','
            << data->actuator_force[steeringFR] << '\n';

        stepCsvNext = data->time + kSteeringSamplePeriod;

        if (data->time - stepCsvLastFlush >= 0.5) {
            stepCsv.flush();
            stepCsvLastFlush = data->time;
        }

        if (elapsed >= 12.0) {
            stepCsv.flush();
            stepCsv.close();
            stepCsvFinished = true;

            std::printf(
                "[F1 STEP TEST] COMPLETE "
                "file=steering_step_test.csv\\n"
            );
        }
    }

    bool StartIMURecording(double timestamp) {

        imuRecorder.stop();

        imuRecordingError = false;

        const auto now =
            std::chrono::system_clock::now()
                .time_since_epoch();

        const auto ticks =
            std::chrono::duration_cast<
                std::chrono::nanoseconds
            >(now).count();

        ++imuRecordingSession;

        const std::string filename =
            "logs/imu/imu_" +
            std::to_string(ticks) +
            "_" +
            std::to_string(imuRecordingSession) +
            ".csv";

        if (!imuRecorder.start(filename)) {

            imuRecordingError = true;

            std::printf(
                "[F1 IMU CSV] ERROR opening %s\\n",
                filename.c_str()
            );

            return false;
        }

        imuRecordingStartTime = timestamp;

        std::printf(
            "[F1 IMU CSV] START file=%s rate=250Hz\\n",
            filename.c_str()
        );

        return true;
    }

    void StopIMURecording() {

        if (imuRecorder.isRecording()) {

            std::printf(
                "[F1 IMU CSV] STOP samples=%llu\\n",
                static_cast<unsigned long long>(
                    imuRecorder.recordedSamples())
            );
        }

        imuRecorder.stop();
    }

    void CaptureIMUGroundTruth(
        const mjModel* model,
        const mjData* data)
    {
        imuGroundTruth = GroundTruthData{};

        auto& gt = imuGroundTruth;
        gt.timestamp = data->time;

        if (!modelReady ||
            chassisQposAdr < 0 ||
            chassisDofAdr < 0 ||
            steerFLQposAdr < 0 ||
            steerFRQposAdr < 0 ||
            chassisQposAdr + 7 > model->nq ||
            chassisDofAdr + 6 > model->nv ||
            steerFLQposAdr >= model->nq ||
            steerFRQposAdr >= model->nq) {
            return;
        }

        const mjtNum* q =
            data->qpos + chassisQposAdr;

        const mjtNum* v =
            data->qvel + chassisDofAdr;

        for (int i = 0; i < 7; ++i) {
            if (!std::isfinite(q[i])) return;
        }

        for (int i = 0; i < 6; ++i) {
            if (!std::isfinite(v[i])) return;
        }

        gt.position = {q[0], q[1], q[2]};

        // Quaternion to local-to-world rotation matrix.
        mjtNum R[9];

        mju_quat2Mat(R, q + 3);

        gt.orientation = {
            std::atan2(R[7], R[8]),
            std::atan2(-R[6], std::hypot(R[7], R[8])),
            std::atan2(R[3], R[0])
        };

        // World linear velocity -> body frame: R^T * v.
        gt.linearVelocity = {
            R[0]*v[0] + R[3]*v[1] + R[6]*v[2],
            R[1]*v[0] + R[4]*v[1] + R[7]*v[2],
            R[2]*v[0] + R[5]*v[1] + R[8]*v[2]
        };

        // Freejoint angular velocity is body-local.
        gt.angularVelocity = {
            v[3], v[4], v[5]
        };

        gt.steeringFL =
            data->qpos[steerFLQposAdr];

        gt.steeringFR =
            data->qpos[steerFRQposAdr];

        gt.stateValid =
            std::isfinite(gt.steeringFL) &&
            std::isfinite(gt.steeringFR);
    }

    void CaptureIMUWheelContacts(
        const mjModel* model,
        const mjData* data)
    {
        auto& gt = imuGroundTruth;

        const int wheelIds[4] = {
            frontLeftCollisionGeomId,
            frontRightCollisionGeomId,
            rearLeftCollisionGeomId,
            rearRightCollisionGeomId
        };

        gt.wheels = {};
        gt.contactsValid = false;

        if (!modelReady ||
            groundGeomId < 0 ||
            groundGeomId >= model->ngeom) {
            return;
        }

        for (int id : wheelIds) {
            if (id < 0 || id >= model->ngeom) return;
        }

        // One pass over the solved contacts.
        for (int i = 0; i < data->ncon; ++i) {

            const mjContact& contact = data->contact[i];

            int otherGeom = -1;

            if (contact.geom[0] == groundGeomId) {
                otherGeom = contact.geom[1];
            } else if (contact.geom[1] == groundGeomId) {
                otherGeom = contact.geom[0];
            } else {
                continue;
            }

            for (int w = 0; w < 4; ++w) {

                if (otherGeom != wheelIds[w]) continue;

                auto& stats = gt.wheels[w];

                ++stats.detectedContacts;

                if (contact.efc_address < 0) break;

                mjtNum wrench[6] = {};

                mj_contactForce(
                    model, data, i, wrench
                );

                if (!std::isfinite(wrench[0]) ||
                    !std::isfinite(wrench[1]) ||
                    !std::isfinite(wrench[2])) {
                    return;
                }

                ++stats.activeContacts;

                stats.normalForce += wrench[0];

                stats.tangentialForce +=
                    std::hypot(wrench[1], wrench[2]);

                break;
            }
        }

        gt.contactsValid = true;
    }
    // ==============================================
    // Initialize or reset LiDAR visualization
    // ==============================================

    void InitializeLiDARVisualization()
    {
        // Remove snapshots from previous sessions.

        LiDARVisualizationBridge::instance().clear();

        // Reset CPU visualization resources.

        lidarVisualizer.reset();

        // Check whether LiDAR is available.

        if (!sensorManager.lidarAvailable()) {
            return;
        }

        // Initialize using the actual sensor configuration.

        const bool initialized =
            lidarVisualizer.initialize(
                sensorManager.lidarConfig()
            );

        if (initialized) {

            std::printf(
                "[F1 LIDAR VIS] Visualizer initialized\n"
            );

        } else {

            std::fprintf(
                stderr,
                "[F1 LIDAR VIS] Initialization failed\n"
            );
        }
    }

    void OnModelLoaded(const mjModel* model) {
        std::lock_guard<std::mutex> lock(controllerMutex);

        imuStepTimestamp = -1.0;
        imuSampleInterval = 0.0;
        imuPreviousTimestamp = -1.0;
        imuLastLogTime = -1.0;
        imuStepPending = false;

        StopIMURecording();

        imuRecordingError = false;

        imuRecordingStartTime = 0.0;

        ResetEncoderTelemetry();

        const bool imuReady =
            sensorManager.initialize(model);
        
        InitializeLiDARPerception();

        liveEKF.initialize(sensorManager);

        // Initialize CPU-side LiDAR visualization.

        InitializeLiDARVisualization();

        std::printf(
            "[F1 ENCODER] Initialization: %s, target_rate=%.1f Hz\n",
            sensorManager.wheelEncoderAvailable()
                ? "SUCCESS" : "UNAVAILABLE",
            sensorManager.wheelEncoderFrequency()
        );

        std::printf(
            "[F1 IMU] Initialization: %s, target_rate=%.1f Hz\n",
            imuReady ? "SUCCESS" : "UNAVAILABLE",
            sensorManager.imuFrequency()
        );
        chassisId = mj_name2id(
            model, mjOBJ_BODY, "chassis"
        );

        modelReady = false;
        lastSteeringLogTime = -1.0;
        previousPostStepTime = -1.0;
        ResetSteeringCsv();
        steeringCaptureKind = -1;
        ResetStepCsv();
        startupController = nullptr;
        dynamicEngaged = false;
        dynamicFault = false;
        dynamicWasActive = false;
        lastDynamicTime = -1.0;

        controllerManager.clear();
        lapTracker.reset();

        chassisDofAdr = -1;
        steeringFL = -1;
        steeringFR = -1;
        steerFLQposAdr = -1;
        steerFRQposAdr = -1;
        steerFLDofAdr = -1;
        steerFRDofAdr = -1;
        groundGeomId = mj_name2id(model, mjOBJ_GEOM, "ground");
        frontLeftCollisionGeomId =
            mj_name2id(model, mjOBJ_GEOM, "FL_collision");
        frontRightCollisionGeomId =
            mj_name2id(model, mjOBJ_GEOM, "FR_collision");

        rearLeftCollisionGeomId =
            mj_name2id(model, mjOBJ_GEOM, "RL_collision");

        rearRightCollisionGeomId =
            mj_name2id(model, mjOBJ_GEOM, "RR_collision");

        chassisQposAdr = -1;
        imuGroundTruth = GroundTruthData{};

        latestIMUGroundTruth = GroundTruthData{};

        imuHistory.clear();

        if (chassisId < 0) return;

        const int jointAdr = model->body_jntadr[chassisId];

        if (model->body_jntnum[chassisId] < 1 ||
            model->jnt_type[jointAdr] != mjJNT_FREE) return;

        chassisDofAdr = model->jnt_dofadr[jointAdr];
        chassisQposAdr = model->jnt_qposadr[jointAdr];

        steeringFL = mj_name2id(
            model, mjOBJ_ACTUATOR, "steering_FL"
        );
        steeringFR = mj_name2id(
            model, mjOBJ_ACTUATOR, "steering_FR"
        );

        motorRL = mj_name2id(
            model, mjOBJ_ACTUATOR, "rear_drive_RL"
        );
        motorRR = mj_name2id(
            model, mjOBJ_ACTUATOR, "rear_drive_RR"
        );

        if (steeringFL < 0 || steeringFR < 0 ||
            motorRL < 0 || motorRR < 0) return;

        const int leftJointId = mj_name2id(
            model, mjOBJ_JOINT, "steer_FL"
        );
        const int rightJointId = mj_name2id(
            model, mjOBJ_JOINT, "steer_FR"
        );

        if (leftJointId < 0 || rightJointId < 0) return;

        steerFLQposAdr = model->jnt_qposadr[leftJointId];
        steerFRQposAdr = model->jnt_qposadr[rightJointId];
        steerFLDofAdr = model->jnt_dofadr[leftJointId];
        steerFRDofAdr = model->jnt_dofadr[rightJointId];


        auto purePursuit = std::make_unique<PurePursuit>(
            "tracks/custom_waypoints.csv"
        );

        startupController = purePursuit.get();
        controllerManager.addNamed(std::move(purePursuit));

        // Register MPC with the curvature-regularised racing line.
        try {
            controllerManager.addNamed(std::make_unique<MPCController>(
                "tracks/custom_waypoints_corner_v4_candidate.csv"
            ));
        } catch (const std::exception& error) {
            std::fprintf(
                stderr,
                "[F1 Racing] MPC registration failed: %s\n",
                error.what()
            );
        }

        try {
            controllerManager.addNamed(
                std::make_unique<DynamicMPCController>(
                    "tracks/custom_waypoints_corner_v4_candidate.csv"
                )
            );

            std::printf(
                "[F1 Racing] Dynamic MPC registered\\n"
            );

        } catch (const std::exception& error) {
            std::fprintf(
                stderr,
                "[F1 Racing] Dynamic MPC registration failed: %s\\n",
                error.what()
            );
        }

        lapTracker = std::make_unique<LapTracker>(
            "tracks/custom_waypoints.csv"
        );

        modelReady = true;

        if (modelReady) {
            std::printf(
                "[F1 Racing] Vehicle detected. "
                "Studio integration initialized.\n"
            );
        } else {
            std::printf(
                "[F1 Racing] No F1 chassis found. "
                "Controller disabled.\n"
            );
        }
    }

    void PreStep(const mjModel* model, mjData* data) {
        std::lock_guard<std::mutex> lock(controllerMutex);

        // Sensors are computed before state integration.
        imuStepTimestamp = data->time;
        imuStepPending = true;

        CaptureIMUGroundTruth(model, data);

        if (!modelReady) return;

        if (!autonomousMode.load()) {

            if (dynamicWasActive) {
                if (auto* dynamic =
                    dynamic_cast<DynamicMPCController*>(
                        controllerManager.active())) {
                    dynamic->reset();
                }

                dynamicWasActive = false;
                dynamicEngaged = false;
                dynamicFault = false;
                lastDynamicTime = -1.0;
            }

            double steering = manualSteering.load();
            double torque = manualTorque.load();

            if (steeringTestMode.load()) {
                const double elapsed =
                    data->time - steeringTestStart.load();

                steering = (elapsed >= 2.0 && elapsed < 7.0)
                    ? 0.25 : 0.0;
                torque = 0.0;
            }

            data->ctrl[steeringFL] = steering;
            data->ctrl[steeringFR] = steering;
            data->ctrl[motorRL] = torque;
            data->ctrl[motorRR] = torque;
            return;
        }

        DrivingController* controller = controllerManager.active();
        if (!controller) return;

        VehicleState state;

        const mjtNum* pos = data->xpos + 3 * chassisId;
        const mjtNum* rotation = data->xmat + 9 * chassisId;
        const mjtNum* velocity = data->qvel + chassisDofAdr;

        state.x = pos[0];
        state.y = pos[1];
        state.heading = std::atan2(rotation[3], rotation[0]);
        state.speed = std::hypot(velocity[0], velocity[1]);

        // Diagnostic only: compare horizontal speed with forward speed.
        const double speedMagnitude =
            std::hypot(velocity[0], velocity[1]);

        const double forwardSpeed =
            velocity[0] * std::cos(state.heading) +
            velocity[1] * std::sin(state.heading);

        if (static_cast<int>(data->time * 10.0) !=
            static_cast<int>((data->time - model->opt.timestep) * 10.0)) {
            std::printf(
                "[MPC SPEED MODEL] t=%.3f "
                "speed_magnitude=%.6f "
                "forward_speed=%.6f "
                "difference=%.6f\n",
                static_cast<double>(data->time),
                speedMagnitude,
                forwardSpeed,
                speedMagnitude - forwardSpeed
            );
        }

        // ==========================================
        // MPC control: steering + optimised acceleration
        // ==========================================
        // Dynamic MPC: independent controller branch.
        if (auto* dynamic =
                dynamic_cast<DynamicMPCController*>(controller)) {

            if (!dynamicWasActive ||
                data->time < lastDynamicTime) {

                dynamic->reset();
                dynamicEngaged = false;
                dynamicFault = false;
            }

            dynamicWasActive = true;
            lastDynamicTime = data->time;

            const double c = std::cos(state.heading);
            const double s = std::sin(state.heading);

            DynamicBicycleState dynamicState;

            // Initial planar chassis-centred convention.
            dynamicState.x = state.x;
            dynamicState.y = state.y;
            dynamicState.heading = state.heading;

            dynamicState.vx =
                velocity[0] * c + velocity[1] * s;

            dynamicState.vy =
                -velocity[0] * s + velocity[1] * c;

            dynamicState.yawRate =
                data->qvel[chassisDofAdr + 5];

            const double previousSteering = 0.5 * (
                data->ctrl[steeringFL] +
                data->ctrl[steeringFR]
            );

            const double actualSteering = 0.5 * (
                data->qpos[steerFLQposAdr] +
                data->qpos[steerFRQposAdr]
            );

            const double actualSteeringRate = 0.5 * (
                data->qvel[steerFLDofAdr] +
                data->qvel[steerFRDofAdr]
            );

            static const LongitudinalControlAdapter torqueAdapter;

            double steering = previousSteering;
            double acceleration = 0.0;

            // Hysteresis avoids rapid switching near the threshold.
            if (!dynamicFault &&
                dynamicEngaged &&
                dynamicState.vx < dynamicExitSpeed) {

                dynamicEngaged = false;
                dynamic->reset();

                std::printf(
                    "[DYNAMIC MPC] Low-speed startup resumed\n"
                );
            }

            if (!dynamicFault &&
                !dynamicEngaged &&
                dynamicState.vx >= dynamicEntrySpeed) {

                dynamicEngaged = true;
                dynamic->reset();

                std::printf(
                    "[DYNAMIC MPC] ENGAGED vx=%.3f\n",
                    dynamicState.vx
                );
            }

            if (dynamicFault) {

                // Latched failure: request deceleration.
                acceleration = state.speed > 0.2 ? -2.0 : 0.0;

            } else if (!dynamicEngaged) {

                // Startup assistance only.
                if (startupController) {
                    steering =
                        startupController->computeSteering(state);
                }

                // Limit startup steering changes.
                const double maxDelta =
                    0.5 * model->opt.timestep;

                steering = std::clamp(
                    steering,
                    previousSteering - maxDelta,
                    previousSteering + maxDelta
                );

                acceleration = std::clamp(
                    dynamicEntrySpeed + 0.3 - dynamicState.vx,
                    0.0,
                    1.0
                );

            } else {

                dynamic->update(
                    dynamicState,
                    data->time,
                    previousSteering,
                    actualSteering,
                    actualSteeringRate
                );

                if (dynamic->hasValidControl() &&
                    dynamic->lastSolveMs() <= 100.0) {

                    const auto command =
                        dynamic->latestControl();

                    steering = command.steering;
                    acceleration = command.acceleration;

                } else {

                    dynamicFault = true;

                    acceleration =
                        state.speed > 0.2 ? -2.0 : 0.0;

                    std::fprintf(
                        stderr,
                        "[DYNAMIC MPC] FAULT: invalid or late control\n"
                    );
                }
            }

            steering = std::clamp(
                steering, -0.4, 0.4
            );

            const double rearTorque =
                torqueAdapter.toTorque(acceleration);

            data->ctrl[steeringFL] = steering;
            data->ctrl[steeringFR] = steering;

            data->ctrl[motorRL] = rearTorque;
            data->ctrl[motorRR] = rearTorque;

            return;
        }

        dynamicWasActive = false;
        dynamicEngaged = false;
        dynamicFault = false;

        if (auto* mpc = dynamic_cast<MPCController*>(controller)) {

            // Read physical steering angles from MuJoCo.
            const double actualSteering =
                0.5 * (
                    data->qpos[steerFLQposAdr] +
                    data->qpos[steerFRQposAdr]
                );

            // MPC solves at 10 Hz, not every physics step.
            const double actualSteeringRate = 0.5 * (
                data->qvel[steerFLDofAdr] +
                data->qvel[steerFRDofAdr]);
            mpc->update(state, data->time,
                        actualSteering, actualSteeringRate);

            // Retain the latest command between updates.
            const BicycleControl control =
                mpc->latestControl();

            const bool valid = mpc->hasValidControl();

            const double steering = valid
                ? std::clamp(
                    control.steering,
                    -0.4,
                    0.4
                )
                : 0.0;

            static const LongitudinalControlAdapter
                torqueAdapter;

            // Convert desired acceleration to rear torque.
            // On failure, use neutral motor commands.
            const double rearTorque = valid
                ? torqueAdapter.toTorque(
                    control.acceleration
                )
                : 0.0;

            data->ctrl[steeringFL] = steering;
            data->ctrl[steeringFR] = steering;

            data->ctrl[motorRL] = rearTorque;
            data->ctrl[motorRR] = rearTorque;

            return;
        }

        // Existing Pure Pursuit logic remains unchanged.

        const double steering = controller->computeSteering(state);

        data->ctrl[steeringFL] = steering;
        data->ctrl[steeringFR] = steering;

        const double targetSpeed =
            controller->computeTargetSpeed(state, 3.0);

        const double speedError = targetSpeed - state.speed;
        const double rearTorque =
            std::clamp(150.0 * speedError, -100.0, 250.0);

        data->ctrl[motorRL] = rearTorque;
        data->ctrl[motorRR] = rearTorque;
    }



    void StopWheelEncoderRecording()
    {
        if (wheelEncoderRecorder.isRecording()) {

            std::printf(
                "[F1 ENCODER CSV] STOP samples=%llu\n",
                static_cast<unsigned long long>(
                    wheelEncoderRecorder.recordedSamples())
            );
        }

        wheelEncoderRecorder.stop();
    }

    void StartWheelEncoderRecording(double timestamp)
    {
        StopWheelEncoderRecording();

        encoderRecordingError = false;

        encoderRecordingStartTime = timestamp;

        const auto ticks =
            std::chrono::duration_cast<
                std::chrono::nanoseconds>(
                std::chrono::system_clock::now()
                    .time_since_epoch()
            ).count();

        const std::string filename =
            "logs/encoders/encoder_" +
            std::to_string(ticks) + "_" +
            std::to_string(++encoderRecordingSession) +
            ".csv";

        if (!wheelEncoderRecorder.start(filename)) {

            encoderRecordingError = true;

            std::printf(
                "[F1 ENCODER CSV] START ERROR file=%s\n",
                filename.c_str()
            );

            return;
        }

        std::printf(
            "[F1 ENCODER CSV] START file=%s rate=100Hz\n",
            filename.c_str()
        );
    }

    void ResetEncoderTelemetry()
    {
        StopWheelEncoderRecording();

        encoderRecordingError = false;
        encoderRecordingStartTime = 0.0;

        encoderSampleInterval = 0.0;
        encoderPreviousTimestamp = -1.0;
        encoderLastLogTime = -1.0;

        latestEncoderGroundTruth = GroundTruthData{};

        latestEncoderDiagnostics =
            WheelEncoderDiagnosticsData{};

        encoderHistory.clear();
    }

    void ProcessWheelEncoderTelemetry()
    {
        const auto& encoder =
            sensorManager.latestWheelEncoder();

        if (!encoder.valid) {
            return;
        }

        // Handle a new acquisition session or time rewind.
        if (encoder.sequence == 1 ||
            encoder.timestamp < encoderPreviousTimestamp) {

            ResetEncoderTelemetry();

            StartWheelEncoderRecording(
                encoder.timestamp
            );
        }

        if (encoderPreviousTimestamp >= 0.0) {

            encoderSampleInterval =
                encoder.timestamp - encoderPreviousTimestamp;
        }

        encoderPreviousTimestamp = encoder.timestamp;

        // Capture the vehicle state belonging to the
        // encoder timestamp, not the previous IMU sample.
        latestEncoderGroundTruth = GroundTruthData{};

        if (imuGroundTruth.stateValid &&
            std::abs(
                imuGroundTruth.timestamp -
                encoder.timestamp
            ) < 1e-9) {

            latestEncoderGroundTruth = imuGroundTruth;
        }

        latestEncoderDiagnostics =
            WheelEncoderDiagnostics::calculate(
                encoder,
                imuGroundTruth,
                sensorManager.vehicleGeometry()
            );

        encoderHistory.push(
            encoder,
            latestEncoderDiagnostics
        );

        if (wheelEncoderRecorder.isRecording()) {

            if (!wheelEncoderRecorder.record(
                    encoder,
                    imuGroundTruth,
                    latestEncoderDiagnostics)) {

                encoderRecordingError = true;

                StopWheelEncoderRecording();

                std::printf(
                    "[F1 ENCODER CSV] WRITE ERROR\n"
                );
            }
        }

        // Diagnostic output at 1 Hz simulation time.
        if (encoderLastLogTime < 0.0 ||
            encoder.timestamp - encoderLastLogTime >=
                1.0 - 1e-9) {

            const double measuredHz =
                encoderSampleInterval > 0.0
                    ? 1.0 / encoderSampleInterval
                    : 0.0;

            const double meanWheelSpeed =
                (
                    encoder.wheels[0].linearVelocity +
                    encoder.wheels[1].linearVelocity +
                    encoder.wheels[2].linearVelocity +
                    encoder.wheels[3].linearVelocity
                ) / 4.0;

            const double referenceVx =
                latestEncoderGroundTruth.stateValid
                    ? latestEncoderGroundTruth.linearVelocity.x
                    : 0.0;

            std::printf(
                "[F1 ENCODER] t=%.3f samples=%llu "
                "rate=%.2fHz interval=%.3fms "
                "fl=%.5f fr=%.5f rl=%.5f rr=%.5f "
                "mean=%.5f gt_vx=%.5f "
                "valid=%d gt_valid=%d\n",

                encoder.timestamp,

                static_cast<unsigned long long>(
                    encoder.sequence),

                measuredHz,
                encoderSampleInterval * 1000.0,

                encoder.wheels[0].linearVelocity,
                encoder.wheels[1].linearVelocity,
                encoder.wheels[2].linearVelocity,
                encoder.wheels[3].linearVelocity,

                meanWheelSpeed,
                referenceVx,

                static_cast<int>(encoder.valid),

                static_cast<int>(
                    latestEncoderGroundTruth.stateValid)
            );

            encoderLastLogTime = encoder.timestamp;
        }
    }

    void PostStep(const mjModel* model, mjData* data) {
        std::lock_guard<std::mutex> lock(controllerMutex);

        // IMU_RUNTIME_INTEGRATION

        if (imuStepPending) {

            imuStepPending = false;

            const double expectedTime =
                imuStepTimestamp + model->opt.timestep;

            // Reject a discontinuous or automatically reset step.
            if (std::abs(data->time - expectedTime) < 1e-8) {

                const bool imuUpdated =
                    sensorManager.update(
                        data, imuStepTimestamp
                    );

                const bool encoderUpdated =
                    sensorManager.wheelEncoderUpdated();

                // Capture contact forces once when
                // either sensor requires them.
                if (imuUpdated || encoderUpdated) {

                    CaptureIMUWheelContacts(
                        model, data
                    );
                }
                liveEKF.update(
                    sensorManager,
                    imuUpdated,
                    encoderUpdated,
                    imuGroundTruth
                );

                // ==============================================
                // LiDAR acquisition and visualization
                // ==============================================

                const bool lidarUpdated =
                    sensorManager.updateLiDAR(
                        data,
                        imuStepTimestamp
                    );

                // Process only newly acquired LiDAR scans.

                if (lidarUpdated) {

                    // Retrieve the latest sensor measurements.

                    const auto& lidarData =
                        sensorManager.latestLiDAR();
                    
                    ProcessLiDARPerception(lidarData);

                    // Retrieve the sensor pose captured
                    // at the time of LiDAR acquisition.

                    const auto& lidarPose =
                        sensorManager.latestLiDARScanPose();

                    // Transform sensor-local coordinates
                    // into world coordinates and assign colours.

                    const bool visualizationUpdated =
                        lidarVisualizer.update(
                            lidarData,
                            lidarPose
                        );

                    if (visualizationUpdated) {

                        // Publish an immutable snapshot for
                        // the Studio application rendering thread.

                        LiDARVisualizationBridge::instance()
                            .publish(lidarVisualizer);

                    } else {

                        // Prevent displaying an invalid scan.

                        LiDARVisualizationBridge::instance()
                            .clear();
                    }
                }
                if (encoderUpdated) {

                    ProcessWheelEncoderTelemetry();
                }

                if (imuUpdated) {

                    const auto& imu = sensorManager.latestIMU();

                    if (imu.sequence == 1 ||
                        imu.timestamp < imuPreviousTimestamp) {

                        imuSampleInterval = 0.0;
                        imuPreviousTimestamp = -1.0;
                        imuLastLogTime = -1.0;
                    }

                    if (imuPreviousTimestamp >= 0.0) {
                        imuSampleInterval =
                            imu.timestamp - imuPreviousTimestamp;
                    }

                    imuPreviousTimestamp = imu.timestamp;

                    // IMU_CSV_RECORDING_INTEGRATED

                    // Sequence restarts when simulation time resets.
                    if (imu.sequence == 1) {

                        StopIMURecording();

                        StartIMURecording(imu.timestamp);
                    }

                    latestIMUGroundTruth =
                        imuGroundTruth;

                    imuHistory.push(
                        imu, latestIMUGroundTruth
                    );

                    if (imuRecorder.isRecording()) {

                        if (!imuRecorder.record(
                                imu, imuGroundTruth)) {

                            imuRecordingError = true;

                            StopIMURecording();

                            std::printf(
                                "[F1 IMU CSV] WRITE ERROR\\n"
                            );
                        }
                    }

                    // Diagnostic output at 1 Hz simulation time.
                    if (imuLastLogTime < 0.0 ||
                        imu.timestamp - imuLastLogTime >= 1.0 - 1e-9) {

                        const double measuredHz =
                            imuSampleInterval > 0.0
                                ? 1.0 / imuSampleInterval
                                : 0.0;

                        std::printf(
                            "[F1 IMU] t=%.3f samples=%llu "
                            "rate=%.2fHz interval=%.3fms "
                            "ax=%.5f ay=%.5f az=%.5f "
                            "gx=%.5f gy=%.5f gz=%.5f valid=%d\n",
                            imu.timestamp,
                            static_cast<unsigned long long>(
                                imu.sequence),
                            measuredHz,
                            imuSampleInterval * 1000.0,
                            imu.linearAcceleration.x,
                            imu.linearAcceleration.y,
                            imu.linearAcceleration.z,
                            imu.angularVelocity.x,
                            imu.angularVelocity.y,
                            imu.angularVelocity.z,
                            static_cast<int>(imu.valid)
                        );

                        imuLastLogTime = imu.timestamp;
                    }
                }

            } else {
                    StopIMURecording();
                    imuRecordingError = false;
                    imuHistory.clear();
                    latestIMUGroundTruth =
                        GroundTruthData{};
                    // Reinitialize sensor acquisition.
                    sensorManager.initialize(model);

                    InitializeLiDARPerception();
                    // Reinitialize state estimation.
                    liveEKF.initialize(sensorManager);
                    // Clear old LiDAR snapshots and
                    // reinitialize the visualizer.

                    InitializeLiDARVisualization();

                    ResetEncoderTelemetry();

                    imuSampleInterval = 0.0;

                    imuPreviousTimestamp = -1.0;

                    imuLastLogTime = -1.0;
            }
        }
        if (!modelReady) return;

        // Rewinding/restarting simulation time starts a fresh CSV capture.
        if (previousPostStepTime >= 0.0 &&
            data->time < previousPostStepTime - 1e-8) {
            ResetSteeringCsv();
            ResetStepCsv();
            lastSteeringLogTime = -1.0;
        }
        previousPostStepTime = data->time;

        if (!lapTracker) return;

        const mjtNum* pos = data->xpos + 3 * chassisId;

        const int previousLaps = lapTracker->completedLaps();

        lapTracker->update(pos[0], pos[1], data->time);

        const int completedLaps = lapTracker->completedLaps();

        if (completedLaps > previousLaps) {
            std::printf(
                "[F1 LAP] lap=%d "
                "lap_time_s=%.3f "
                "best_lap_s=%.3f "
                "simulation_time_s=%.3f\n",
                completedLaps,
                lapTracker->lastLapTime(),
                lapTracker->bestLapTime(),
                static_cast<double>(data->time)
            );
        }

        VehicleState state;
        const mjtNum* rotation = data->xmat + 9 * chassisId;
        const mjtNum* velocity = data->qvel + chassisDofAdr;

        state.x = pos[0];
        state.y = pos[1];
        state.heading = std::atan2(rotation[3], rotation[0]);
        state.speed = std::hypot(velocity[0], velocity[1]);

        currentSpeed = state.speed * 3.6;
        const DrivingController* controller = controllerManager.active();
        currentCTE = controller
            ? controller->crossTrackError(state)
            : 0.0;
        simulationTime = data->time;

        // ======================================================
        // F1 VEHICLE DYNAMICS DIAGNOSTICS — OBSERVATION ONLY
        // ======================================================

        {
            static std::ofstream dynamicsCsv;
            static double previousTime = -1.0;
            static double previousLateralSpeed = 0.0;

            const bool capture =
                autonomousMode.load() &&
                dynamic_cast<const MPCController*>(controller) != nullptr;

            if (!capture || (previousTime >= 0.0 &&
                            data->time < previousTime)) {
                if (dynamicsCsv.is_open()) {
                    dynamicsCsv.close();
                }
                previousTime = -1.0;
            }

            if (capture) {
                if (!dynamicsCsv.is_open()) {
                    dynamicsCsv.open("f1_vehicle_dynamics_100hz.csv",
                                    std::ios::trunc);

                    if (dynamicsCsv.is_open()) {
                        dynamicsCsv
                            << "time_s,speed_mps,forward_mps,lateral_mps,"
                            << "yaw_rate_rad_s,lateral_accel_mps2,"
                            << "sideslip_deg,cte_m\n";
                    }
                }

                const double c = std::cos(state.heading);
                const double s = std::sin(state.heading);

                const double vx = velocity[0] * c + velocity[1] * s;
                const double vy = -velocity[0] * s + velocity[1] * c;

                const double yawRate =
                    data->qvel[chassisDofAdr + 5];

                const double dt =
                    previousTime < 0.0 ? 0.0 : data->time - previousTime;

                if (previousTime < 0.0 || dt >= 0.00999) {
                    const double lateralAcceleration =
                        dt > 0.0
                            ? (vy - previousLateralSpeed) / dt
                                + yawRate * vx
                            : 0.0;

                    const double sideslipDeg =
                        std::atan2(vy, vx) * 180.0 / 3.141592653589793;

                    if (dynamicsCsv.is_open() && dt > 0.0) {
                        dynamicsCsv
                            << data->time << ','
                            << state.speed << ','
                            << vx << ','
                            << vy << ','
                            << yawRate << ','
                            << lateralAcceleration << ','
                            << sideslipDeg << ','
                            << currentCTE << '\n';
                    }

                    previousTime = data->time;
                    previousLateralSpeed = vy;
                }
            }
        }

        // Record either autonomous controller at 100 Hz when available.
        // Never change control outputs or vehicle physics here.
        int captureKind = -1;
        const char* csvFilename = nullptr;
        if (autonomousMode.load() && controller != nullptr) {
            if (dynamic_cast<const MPCController*>(controller)) {
                captureKind = 0;
                csvFilename = "steering_100hz_mpc.csv";
            } else if (
                dynamic_cast<const DynamicMPCController*>(controller)) {
                captureKind = 2;
                csvFilename = "steering_100hz_dynamic_mpc.csv";

            } else if (dynamic_cast<const PurePursuit*>(controller)) {
                captureKind = 1;
                csvFilename = "steering_100hz_pure_pursuit.csv";
            }
        }

        if (captureKind != steeringCaptureKind) {
            ResetSteeringCsv();
            steeringCaptureKind = captureKind;
        }
        if (csvFilename != nullptr) {
            RecordSteering100Hz(model, data, csvFilename);
        }

        // Capture the manual steering response after physics.
        if (!autonomousMode.load() &&
            steeringTestMode.load()) {
            RecordSteeringStep(model, data);
        } else if (stepCsv.is_open()) {
            ResetStepCsv();
        }

        // Diagnostic: compare MPC steering targets
        // against actual MuJoCo steering-joint angles.
        if (controller) {

            if (data->time < lastSteeringLogTime) {
                lastSteeringLogTime = -1.0;
            }

            if (lastSteeringLogTime < 0.0 ||
                data->time - lastSteeringLogTime >= 0.099) {

                const int leftJoint = mj_name2id(
                    model, mjOBJ_JOINT, "steer_FL"
                );

                const int rightJoint = mj_name2id(
                    model, mjOBJ_JOINT, "steer_FR"
                );

                if (leftJoint >= 0 && rightJoint >= 0) {
                    const double leftCommand =
                        data->ctrl[steeringFL];

                    const double rightCommand =
                        data->ctrl[steeringFR];

                    const double leftActual =
                        data->qpos[
                            model->jnt_qposadr[leftJoint]
                        ];

                    const double rightActual =
                        data->qpos[
                            model->jnt_qposadr[rightJoint]
                        ];

                    // Diagnostic only: compare bicycle yaw prediction
                    // against measured chassis angular velocity.
                    if (dynamic_cast<const MPCController*>(controller)) {
                        const double c = std::cos(state.heading);
                        const double s = std::sin(state.heading);

                        const double forwardSpeed =
                            velocity[0] * c + velocity[1] * s;

                        const double lateralSpeed =
                            -velocity[0] * s + velocity[1] * c;

                        // Local vertical angular velocity;
                        // approximates heading rate on a level track.
                        const double actualYawRate =
                            data->qvel[chassisDofAdr + 5];

                        const double averageSteering =
                            0.5 * (leftActual + rightActual);

                        const double predictedYawRate =
                            (forwardSpeed / 3.6) *
                            std::tan(averageSteering);

                        const double rearLateralSpeed =
                            lateralSpeed - 1.8 * actualYawRate;

                        std::printf(
                            "[F1 YAW MODEL] t=%.2f "
                            "forward_mps=%.4f "
                            "rear_lateral_mps=%.4f "
                            "steer_rad=%.4f "
                            "predicted_yaw=%.5f "
                            "actual_yaw=%.5f "
                            "yaw_error=%.5f\\n",
                            data->time,
                            forwardSpeed,
                            rearLateralSpeed,
                            averageSteering,
                            predictedYawRate,
                            actualYawRate,
                            actualYawRate - predictedYawRate
                        );
                    }

                    std::printf(
                        "[F1 ACTUATOR] controller=%s t=%.2f "
                        "FL_cmd=%.4f FL_actual=%.4f FL_error=%.4f "
                        "FR_cmd=%.4f FR_actual=%.4f FR_error=%.4f\n",
                        autonomousMode.load() ? controller->name().c_str() : "MANUAL",
                        data->time,
                        leftCommand,
                        leftActual,
                        leftCommand - leftActual,
                        rightCommand,
                        rightActual,
                        rightCommand - rightActual
                    );

                    // Measure actual MuJoCo steering actuator forces.
                    if (!autonomousMode.load() || dynamic_cast<const MPCController*>(controller)) {
                        std::printf(
                            "[F1 STEER FORCE] t=%.2f "
                            "FL_Nm=%.2f FR_Nm=%.2f\n",
                            data->time,
                            static_cast<double>(
                                data->actuator_force[steeringFL]
                            ),
                            static_cast<double>(
                                data->actuator_force[steeringFR]
                            )
                        );
                    }
                }

                // MPC speed diagnostics at the existing 10 Hz interval.
                if (const auto* mpc =
                        dynamic_cast<const MPCController*>(controller)) {

                    const double targetSpeed =
                        mpc->computeTargetSpeed(state, 4.0);

                    const BicycleControl command =
                        mpc->latestControl();

                    std::printf(
                        "[F1 SPEED] t=%.2f "
                        "actual_mps=%.3f actual_kmh=%.2f "
                        "target_mps=%.3f target_kmh=%.2f "
                        "accel_cmd=%.3f rear_torque_each=%.2f "
                        "valid=%d\n",
                        data->time,
                        state.speed,
                        state.speed * 3.6,
                        targetSpeed,
                        targetSpeed * 3.6,
                        command.acceleration,
                        static_cast<double>(data->ctrl[motorRL]),
                        mpc->hasValidControl() ? 1 : 0
                    );
                }

                // MPC reference-trajectory tracking diagnostics.
                if (dynamic_cast<const MPCController*>(controller)) {
                    std::printf(
                        "[F1 TRACK] t=%.2f "
                        "distance_m=%.4f speed_kmh=%.2f\n",
                        data->time,
                        currentCTE,
                        currentSpeed
                    );
                }

                lastSteeringLogTime = data->time;
            }
        }
    }

    void DrawIMUPlots()
    {
        if (!ImGui::CollapsingHeader(
                "Live IMU Graphs")) {
            return;
        }

        if (ImPlot::GetCurrentContext() == nullptr) {

            ImGui::TextUnformatted(
                "ImPlot context unavailable."
            );

            return;
        }

        if (imuHistory.size() == 0) {

            ImGui::TextUnformatted(
                "Waiting for IMU measurements..."
            );

            return;
        }

        imuHistory.snapshot(imuPlotSnapshot);

        const int count =
            static_cast<int>(
                imuPlotSnapshot.count
            );

        const double latest =
            imuHistory.latestTimestamp();

        const double xMax =
            std::max(
                IMUHistoryBuffer::HistorySeconds,
                latest
            );

        const double xMin =
            xMax - IMUHistoryBuffer::HistorySeconds;

        const double* timestamps =
            imuPlotSnapshot.timestamps.data();

        const auto& channels =
            imuPlotSnapshot.channels;

        ImGui::Text(
            "History: %d / %zu samples",
            count,
            IMUHistoryBuffer::Capacity
        );

        ImGui::TextUnformatted(
            "Window: 10 seconds (simulation time)"
        );

        const ImVec2 plotSize(-1, 180);

        auto setupAxes = [&](const char* units) {

            ImPlot::SetupAxes(
                "Simulation time (s)",
                units,
                ImPlotAxisFlags_None,
                ImPlotAxisFlags_AutoFit
            );

            ImPlot::SetupAxisLimits(
                ImAxis_X1,
                xMin,
                xMax,
                ImPlotCond_Always
            );
        };

        auto plotChannel = [&](
            const char* label,
            int channel) {

            ImPlot::PlotLine(
                label,
                timestamps,
                channels[channel].data(),
                count
            );
        };


        // Accelerometer.

        if (ImGui::CollapsingHeader(
                "Accelerometer Graph",
                ImGuiTreeNodeFlags_DefaultOpen)) {

            if (ImPlot::BeginPlot(
                    "Raw acceleration##imu_accel",
                    plotSize)) {

                setupAxes("m/s^2");

                plotChannel(
                    "Ax", IMUHistoryBuffer::Ax
                );

                plotChannel(
                    "Ay", IMUHistoryBuffer::Ay
                );

                plotChannel(
                    "Az", IMUHistoryBuffer::Az
                );

                ImPlot::EndPlot();
            }
        }


        // Gyroscope.

        if (ImGui::CollapsingHeader(
                "Gyroscope Graph",
                ImGuiTreeNodeFlags_DefaultOpen)) {

            if (ImPlot::BeginPlot(
                    "Angular velocity##imu_gyro",
                    plotSize)) {

                setupAxes("rad/s");

                plotChannel(
                    "Gx", IMUHistoryBuffer::Gx
                );

                plotChannel(
                    "Gy", IMUHistoryBuffer::Gy
                );

                plotChannel(
                    "Gz", IMUHistoryBuffer::Gz
                );

                ImPlot::EndPlot();
            }
        }


        // Ground truth comparison.

        if (ImGui::CollapsingHeader(
                "Yaw Rate Comparison")) {

            if (ImPlot::BeginPlot(
                    "IMU vs ground truth##imu_yaw",
                    plotSize)) {

                setupAxes("rad/s");

                plotChannel(
                    "IMU Gz",
                    IMUHistoryBuffer::Gz
                );

                plotChannel(
                    "Ground truth Wz",
                    IMUHistoryBuffer::GroundTruthWz
                );

                ImPlot::EndPlot();
            }
        }


        // Four-wheel normal forces.

        if (ImGui::CollapsingHeader(
                "Tyre Normal Forces")) {

            if (ImPlot::BeginPlot(
                    "Wheel forces##imu_contacts",
                    plotSize)) {

                setupAxes("Force (N)");

                plotChannel(
                    "FL", IMUHistoryBuffer::FLNormal
                );

                plotChannel(
                    "FR", IMUHistoryBuffer::FRNormal
                );

                plotChannel(
                    "RL", IMUHistoryBuffer::RLNormal
                );

                plotChannel(
                    "RR", IMUHistoryBuffer::RRNormal
                );

                ImPlot::EndPlot();
            }
        }
    }





    // F1_EKF_VISUALIZATION

    estimation::EKFHistoryBuffer::Snapshot
        ekfPlotSnapshot;


    void DrawEKFPlots()
    {
        using History =
            estimation::EKFHistoryBuffer;

        using Channel = History::Channel;

        if (!liveEKF.enabled()) {

            return;
        }

        const auto& estimator =
            liveEKF.estimator();

        const auto& config =
            estimator.config();

        if (!config.visualization.enabled) {

            return;
        }

        if (!ImGui::CollapsingHeader(
                "EKF State Estimation",
                ImGuiTreeNodeFlags_DefaultOpen
            )) {

            return;
        }

        ImGui::PushID("F1_EKF");

        const auto& stats =
            estimator.statistics();

        const auto& filterStats =
            estimator.filterStatistics();

        const auto& state =
            estimator.latestOutput();


        // ======================================
        // Estimator status
        // ======================================

        ImVec4 statusColor(
            0.9f, 0.75f, 0.2f, 1.0f
        );

        if (estimator.status() ==
            estimation::EstimatorStatus::Running) {

            statusColor = ImVec4(
                0.2f, 0.85f, 0.3f, 1.0f
            );

        } else if (estimator.status() ==
                   estimation::EstimatorStatus::Faulted) {

            statusColor = ImVec4(
                0.95f, 0.2f, 0.2f, 1.0f
            );
        }

        ImGui::TextColored(
            statusColor,
            "Status: %s",
            estimation::LiveEKFIntegration::statusName(
                estimator.status()
            )
        );

        ImGui::TextUnformatted(
            "Mode: Shadow estimation"
        );

        ImGui::TextUnformatted(
            "Controller: Existing ground truth"
        );

        ImGui::Text(
            "IMU: %.0f Hz | Output: %.0f Hz",
            config.timing.predictionFrequency,
            config.timing.outputFrequency
        );

        ImGui::Text(
            "Predictions: %llu",
            static_cast<unsigned long long>(
                filterStats.predictionCount
            )
        );

        ImGui::Text(
            "Accepted corrections: %llu",
            static_cast<unsigned long long>(
                stats.acceptedWheelCorrections
            )
        );

        ImGui::Text(
            "Gated corrections: %llu",
            static_cast<unsigned long long>(
                stats.gatedWheelCorrections
            )
        );

        ImGui::Text(
            "Numerical failures: %llu",
            static_cast<unsigned long long>(
                filterStats.numericalFailures
            )
        );

        if (!estimator.lastError().empty()) {

            ImGui::TextWrapped(
                "%s",
                estimator.lastError().c_str()
            );
        }


        // ======================================
        // Latest estimated state
        // ======================================

        if (state.valid) {

            ImGui::Separator();

            ImGui::Text(
                "Last output time: %.3f s",
                state.timestamp
            );

            ImGui::Text(
                "Position: %.3f, %.3f m",
                state.x(),
                state.y()
            );

            ImGui::Text(
                "Yaw: %.5f rad",
                state.yaw()
            );

            ImGui::Text(
                "Vx: %.3f m/s",
                state.vx()
            );

            ImGui::Text(
                "Vy: %.3f m/s",
                state.vy()
            );

            ImGui::Text(
                "Speed: %.3f m/s",
                state.speed()
            );

            ImGui::Text(
                "Bias Ax: %.6f m/s^2",
                state.biasAx()
            );

            ImGui::Text(
                "Bias Ay: %.6f m/s^2",
                state.biasAy()
            );

            ImGui::Text(
                "Bias Gz: %.6f rad/s",
                state.biasGz()
            );
        }


        // ======================================
        // Obtain chronological history
        // ======================================

        liveEKF.history().snapshot(
            ekfPlotSnapshot
        );

        const int count =
            static_cast<int>(
                ekfPlotSnapshot.count
            );

        if (count == 0) {

            ImGui::TextUnformatted(
                "Waiting for EKF output..."
            );

            ImGui::PopID();

            return;
        }

        const double* timestamps =
            ekfPlotSnapshot.timestamps.data();

        const double endTime =
            timestamps[count - 1];

        const double startTime =
            std::max(
                0.0,
                endTime - 10.0
            );

        auto channel = [&](Channel c) {

            return ekfPlotSnapshot
                .values[c].data();
        };


        // ======================================
        // Common time-series plot setup
        // ======================================

        auto beginTimePlot = [&](
            const char* title,
            const char* units
        ) {

            if (!ImPlot::BeginPlot(
                    title,
                    ImVec2(-1, 180)
                )) {

                return false;
            }

            ImPlot::SetupAxes(
                "Time (s)",
                units,
                ImPlotAxisFlags_None,
                ImPlotAxisFlags_AutoFit
            );

            ImPlot::SetupAxisLimits(
                ImAxis_X1,
                startTime,
                std::max(
                    startTime + 0.01,
                    endTime
                ),
                ImGuiCond_Always
            );

            return true;
        };


        auto plotChannel = [&](
            const char* name,
            Channel c
        ) {

            ImPlot::PlotLine(
                name,
                timestamps,
                channel(c),
                count
            );
        };


        // ======================================
        // Latest localization errors
        // ======================================

        const int last = count - 1;

        ImGui::Separator();

        ImGui::Text(
            "Position error: %.4f m",
            channel(History::PositionError)[last]
        );

        ImGui::Text(
            "Heading error: %.5f rad",
            channel(History::HeadingError)[last]
        );

        ImGui::Text(
            "Vx error: %.4f m/s",
            channel(History::VelocityXError)[last]
        );

        ImGui::Text(
            "Vy error: %.4f m/s",
            channel(History::VelocityYError)[last]
        );


        // ======================================
        // Estimated trajectory
        // ======================================

        if (ImPlot::BeginPlot(
                "Local Odometry Trajectory",
                ImVec2(-1, 260),
                ImPlotFlags_Equal
            )) {

            ImPlot::SetupAxes(
                "X (m)",
                "Y (m)",
                ImPlotAxisFlags_AutoFit,
                ImPlotAxisFlags_AutoFit
            );

            ImPlot::PlotLine(
                "Ground truth",
                channel(History::GroundTruthX),
                channel(History::GroundTruthY),
                count
            );

            ImPlot::PlotLine(
                "EKF estimate",
                channel(History::PositionX),
                channel(History::PositionY),
                count
            );

            ImPlot::EndPlot();
        }


        // ======================================
        // Longitudinal velocity
        // ======================================

        if (beginTimePlot(
                "Longitudinal Velocity",
                "Velocity (m/s)"
            )) {

            plotChannel(
                "Ground truth Vx",
                History::GroundTruthVx
            );

            plotChannel(
                "Estimated Vx",
                History::VelocityX
            );

            ImPlot::EndPlot();
        }


        // ======================================
        // Lateral velocity
        // ======================================

        if (beginTimePlot(
                "Lateral Velocity",
                "Velocity (m/s)"
            )) {

            plotChannel(
                "Ground truth Vy",
                History::GroundTruthVy
            );

            plotChannel(
                "Estimated Vy",
                History::VelocityY
            );

            ImPlot::EndPlot();
        }


        // ======================================
        // Heading
        // ======================================

        if (beginTimePlot(
                "Vehicle Heading",
                "Yaw (rad)"
            )) {

            plotChannel(
                "Ground truth yaw",
                History::GroundTruthYaw
            );

            plotChannel(
                "Estimated yaw",
                History::Heading
            );

            ImPlot::EndPlot();
        }


        // ======================================
        // Localization error
        // ======================================

        if (beginTimePlot(
                "Position Error",
                "Error (m)"
            )) {

            plotChannel(
                "Position error",
                History::PositionError
            );

            ImPlot::EndPlot();
        }

        if (beginTimePlot(
                "Heading Error",
                "Error (rad)"
            )) {

            plotChannel(
                "Heading error",
                History::HeadingError
            );

            ImPlot::EndPlot();
        }


        // ======================================
        // Velocity errors
        // ======================================

        if (beginTimePlot(
                "Velocity Errors",
                "Error (m/s)"
            )) {

            plotChannel(
                "Vx error",
                History::VelocityXError
            );

            plotChannel(
                "Vy error",
                History::VelocityYError
            );

            ImPlot::EndPlot();
        }


        // ======================================
        // Accelerometer biases
        // ======================================

        if (beginTimePlot(
                "Accelerometer Biases",
                "Bias (m/s^2)"
            )) {

            plotChannel(
                "Bias Ax",
                History::BiasAx
            );

            plotChannel(
                "Bias Ay",
                History::BiasAy
            );

            ImPlot::EndPlot();
        }


        // ======================================
        // Gyroscope bias
        // ======================================

        if (beginTimePlot(
                "Gyroscope Bias",
                "Bias (rad/s)"
            )) {

            plotChannel(
                "Bias Gz",
                History::BiasGz
            );

            ImPlot::EndPlot();
        }


        // ======================================
        // State uncertainty
        // ======================================

        if (beginTimePlot(
                "Position Uncertainty",
                "Std. dev. (m)"
            )) {

            plotChannel(
                "Sigma X",
                History::SigmaX
            );

            plotChannel(
                "Sigma Y",
                History::SigmaY
            );

            ImPlot::EndPlot();
        }

        if (beginTimePlot(
                "Velocity Uncertainty",
                "Std. dev. (m/s)"
            )) {

            plotChannel(
                "Sigma Vx",
                History::SigmaVx
            );

            plotChannel(
                "Sigma Vy",
                History::SigmaVy
            );

            ImPlot::EndPlot();
        }

        if (beginTimePlot(
                "Heading Uncertainty",
                "Std. dev. (rad)"
            )) {

            plotChannel(
                "Sigma yaw",
                History::SigmaYaw
            );

            ImPlot::EndPlot();
        }


        // ======================================
        // Wheel innovations
        // ======================================

        if (beginTimePlot(
                "Wheel Measurement Innovations",
                "Innovation (m/s)"
            )) {

            plotChannel(
                "Front left",
                History::InnovationFL
            );

            plotChannel(
                "Front right",
                History::InnovationFR
            );

            ImPlot::EndPlot();
        }


        // ======================================
        // Innovation gating
        // ======================================

        if (beginTimePlot(
                "Normalized Innovation Squared",
                "NIS"
            )) {

            plotChannel(
                "Front left NIS",
                History::NISFL
            );

            plotChannel(
                "Front right NIS",
                History::NISFR
            );

            if (config.innovationGating.enabled) {

                const double threshold =
                    config.innovationGating
                        .nisThreshold;

                const double thresholdX[2] = {
                    startTime,
                    std::max(
                        startTime + 0.01,
                        endTime
                    )
                };

                const double thresholdY[2] = {
                    threshold,
                    threshold
                };

                ImPlot::PlotLine(
                    "Gating threshold",
                    thresholdX,
                    thresholdY,
                    2
                );
            }

            ImPlot::EndPlot();
        }

        ImGui::PopID();
    }



    void DrawWheelEncoderPlots()
    {
        if (!ImGui::CollapsingHeader(
                "Live Wheel Encoder Graphs")) {

            return;
        }

        if (ImPlot::GetCurrentContext() == nullptr) {

            ImGui::TextUnformatted(
                "ImPlot context unavailable."
            );

            return;
        }

        if (encoderHistory.size() == 0) {

            ImGui::TextUnformatted(
                "Waiting for encoder measurements..."
            );

            return;
        }

        encoderHistory.snapshot(
            encoderPlotSnapshot
        );

        using History = WheelEncoderHistoryBuffer;

        const int count =
            static_cast<int>(
                encoderPlotSnapshot.count
            );

        const double latest =
            encoderHistory.latestTimestamp();

        const double xMax = std::max(
            History::HistorySeconds,
            latest
        );

        const double xMin =
            xMax - History::HistorySeconds;

        const double* timestamps =
            encoderPlotSnapshot.timestamps.data();

        const auto& channels =
            encoderPlotSnapshot.channels;

        ImGui::Text(
            "History: %d / %zu samples",
            count,
            History::Capacity
        );

        ImGui::TextUnformatted(
            "Window: 10 seconds (simulation time)"
        );

        const ImVec2 plotSize(-1, 180);

        constexpr const char* wheelNames[4] = {
            "FL", "FR", "RL", "RR"
        };

        constexpr const char* measuredNames[4] = {
            "FL measured",
            "FR measured",
            "RL measured",
            "RR measured"
        };

        constexpr const char* referenceNames[4] = {
            "FL reference",
            "FR reference",
            "RL reference",
            "RR reference"
        };


        // Configure axes consistently.

        auto setupAxes = [&](const char* units) {

            ImPlot::SetupAxes(
                "Simulation time (s)",
                units,
                ImPlotAxisFlags_None,
                ImPlotAxisFlags_AutoFit
            );

            ImPlot::SetupAxisLimits(
                ImAxis_X1,
                xMin,
                xMax,
                ImPlotCond_Always
            );
        };


        // Plot one channel.

        auto plotChannel = [&](
            const char* label,
            int channel) {

            ImPlot::PlotLine(
                label,
                timestamps,
                channels[channel].data(),
                count
            );
        };


        // Plot all four wheels for one channel group.

        auto plotFourWheels = [&](int baseChannel) {

            for (int i = 0; i < 4; ++i) {

                plotChannel(
                    wheelNames[i],
                    baseChannel + i
                );
            }
        };


        // ==========================================
        // Graph 1: Angular velocity
        // ==========================================

        if (ImGui::CollapsingHeader(
                "Wheel Angular Velocity",
                ImGuiTreeNodeFlags_DefaultOpen)) {

            if (ImPlot::BeginPlot(
                    "Angular velocity##encoder_omega",
                    plotSize)) {

                setupAxes("rad/s");

                plotFourWheels(
                    History::AngularVelocity
                );

                ImPlot::EndPlot();
            }
        }


        // ==========================================
        // Graph 2: Wheel speed vs reference
        // ==========================================

        if (ImGui::CollapsingHeader(
                "Wheel Speed vs Reference",
                ImGuiTreeNodeFlags_DefaultOpen)) {

            if (ImPlot::BeginPlot(
                    "Rolling velocity##encoder_speed",
                    plotSize)) {

                setupAxes("m/s");

                for (int i = 0; i < 4; ++i) {

                    plotChannel(
                        measuredNames[i],
                        History::WheelSpeed + i
                    );

                    plotChannel(
                        referenceNames[i],
                        History::ReferenceVelocity + i
                    );
                }

                ImPlot::EndPlot();
            }
        }


        // ==========================================
        // Graph 3: Rolling-speed discrepancy
        // ==========================================

        if (ImGui::CollapsingHeader(
                "Rolling-Speed Discrepancy")) {

            if (ImPlot::BeginPlot(
                    "Measured minus reference##encoder_error",
                    plotSize)) {

                setupAxes("m/s");

                plotFourWheels(
                    History::VelocityError
                );

                ImPlot::EndPlot();
            }
        }


        // ==========================================
        // Graph 4: Longitudinal slip estimate
        // ==========================================

        if (ImGui::CollapsingHeader(
                "Longitudinal Slip Estimate")) {

            if (ImPlot::BeginPlot(
                    "Contact-aware slip##encoder_slip",
                    plotSize)) {

                setupAxes("Slip (%)");

                plotFourWheels(
                    History::SlipPercent
                );

                ImPlot::EndPlot();
            }

            ImGui::TextWrapped(
                "Slip is unavailable when contact "
                "is invalid, normal force is zero, "
                "or reference speed is too low."
            );
        }
    }

    void DrawWheelEncoderTelemetry()
    {
        if (!ImGui::CollapsingHeader(
                "Wheel Encoder Telemetry",
                ImGuiTreeNodeFlags_DefaultOpen)) {

            return;
        }

        const auto& encoder =
            sensorManager.latestWheelEncoder();

        ImGui::Text(
            "Encoder Status: %s",

            !sensorManager.wheelEncoderAvailable()
                ? "UNAVAILABLE"
                : encoder.valid ? "ACTIVE" : "WAITING"
        );

        ImGui::Text(
            "Target rate: %.1f Hz",
            sensorManager.wheelEncoderFrequency()
        );

        ImGui::Text(
            "Measured rate: %.2f Hz",
            encoderSampleInterval > 0.0
                ? 1.0 / encoderSampleInterval
                : 0.0
        );

        ImGui::Text(
            "Sample interval: %.3f ms",
            encoderSampleInterval * 1000.0
        );

        ImGui::Text(
            "Samples: %llu",
            static_cast<unsigned long long>(
                sensorManager.wheelEncoderSampleCount())
        );

        ImGui::Text(
            "Timestamp: %.3f s",
            encoder.timestamp
        );

        ImGui::Separator();

        ImGui::TextUnformatted("Encoder CSV Recording");

        ImGui::Text(
            "Recording: %s",
            encoderRecordingError
                ? "ERROR"
                : wheelEncoderRecorder.isRecording()
                    ? "ACTIVE"
                    : "WAITING"
        );

        ImGui::Text(
            "Recorded samples: %llu",
            static_cast<unsigned long long>(
                wheelEncoderRecorder.recordedSamples())
        );

        ImGui::Text(
            "Recording duration: %.3f s",
            wheelEncoderRecorder.isRecording()
                ? encoder.timestamp
                    - encoderRecordingStartTime
                : 0.0
        );

        if (!wheelEncoderRecorder.filename().empty()) {

            ImGui::TextWrapped(
                "File: %s",
                wheelEncoderRecorder.filename().c_str()
            );
        }

        if (!encoder.valid) {
            ImGui::Separator();
            return;
        }

        ImGui::Separator();

        constexpr const char* wheelNames[4] = {
            "FL", "FR", "RL", "RR"
        };

        if (ImGui::BeginTable(
                "WheelEncoderMeasurements", 4,
                ImGuiTableFlags_Borders |
                ImGuiTableFlags_RowBg)) {

            ImGui::TableSetupColumn("Wheel");
            ImGui::TableSetupColumn("Angle (rad)");
            ImGui::TableSetupColumn("Omega (rad/s)");
            ImGui::TableSetupColumn("Speed (m/s)");

            ImGui::TableHeadersRow();

            for (int i = 0; i < 4; ++i) {

                const auto& wheel = encoder.wheels[i];

                ImGui::TableNextRow();

                ImGui::TableSetColumnIndex(0);
                ImGui::TextUnformatted(wheelNames[i]);

                ImGui::TableSetColumnIndex(1);
                ImGui::Text("%+.3f", wheel.angularPosition);

                ImGui::TableSetColumnIndex(2);
                ImGui::Text("%+.3f", wheel.angularVelocity);

                ImGui::TableSetColumnIndex(3);
                ImGui::Text("%+.3f", wheel.linearVelocity);
            }

            ImGui::EndTable();
        }

        const double meanWheelSpeed =
            (
                encoder.wheels[0].linearVelocity +
                encoder.wheels[1].linearVelocity +
                encoder.wheels[2].linearVelocity +
                encoder.wheels[3].linearVelocity
            ) / 4.0;

        ImGui::Separator();

        ImGui::Text(
            "Mean wheel speed: %+.4f m/s",
            meanWheelSpeed
        );

        const bool gtValid =
            latestEncoderGroundTruth.stateValid &&
            std::abs(
                encoder.timestamp -
                latestEncoderGroundTruth.timestamp
            ) < 1e-9;

        ImGui::Text(
            "Ground truth: %s",
            gtValid ? "AVAILABLE" : "UNAVAILABLE"
        );

        if (gtValid) {

            const double vx =
                latestEncoderGroundTruth.linearVelocity.x;

            ImGui::Text(
                "GT forward speed: %+.4f m/s",
                vx
            );

            ImGui::Text(
                "Mean wheel - GT: %+.4f m/s",
                meanWheelSpeed - vx
            );
        }

        ImGui::TextWrapped(
            "Wheel speeds use nominal tyre radii. "
            "Cornering and tyre slip may affect comparison."
        );

        DrawWheelEncoderPlots();
        DrawEKFPlots();

        ImGui::Separator();
    }

    // ==============================================
    // LiDAR visualization GUI controls
    // ==============================================

    void DrawLiDARVisualizationControls()
    {
        // ==========================================
        // Validate sensor availability
        // ==========================================

        if (!sensorManager.lidarAvailable()) {

            return;
        }

        if (!ImGui::CollapsingHeader(
                "LiDAR Visualization",
                ImGuiTreeNodeFlags_DefaultOpen)) {

            return;
        }

        ImGui::PushID("LiDARVisualizationControls");

        // ==========================================
        // Sensor information
        // ==========================================

        ImGui::TextUnformatted(
            "Ouster OS1-64"
        );

        ImGui::Text(
            "Acquisition frequency: %.1f Hz",
            sensorManager.lidarFrequency()
        );

        ImGui::Text(
            "Visualization points: %zu",
            lidarVisualizer.pointCount()
        );

        ImGui::Text(
            "Scan sequence: %llu",

            static_cast<unsigned long long>(
                lidarVisualizer.sequence()
            )
        );

        ImGui::Text(
            "Scan timestamp: %.3f s",
            lidarVisualizer.timestamp()
        );

        ImGui::Separator();

        // ==========================================
        // Enable / disable visualization
        // ==========================================

        bool visualizationEnabled =
            lidarVisualizer.isEnabled();

        if (ImGui::Checkbox(
                "Enable visualization",
                &visualizationEnabled)) {

            lidarVisualizer.setEnabled(
                visualizationEnabled
            );

            if (!visualizationEnabled) {

                // Immediately invalidate the published
                // point cloud.

                LiDARVisualizationBridge::instance()
                    .clear();
            }

            std::printf(
                "[F1 LIDAR VIS] Visualization: %s\n",
                visualizationEnabled
                    ? "ENABLED"
                    : "DISABLED"
            );
        }

        // ==========================================
        // Colour mode selection
        // ==========================================

        int colorMode =
            lidarVisualizer.colorMode() ==
                LiDARColorMode::Range
            ? 0
            : 1;

        const char* colorModes[] = {

            "Range",
            "Height"
        };

        if (ImGui::Combo(
                "Colour mode",
                &colorMode,
                colorModes,
                2)) {

            const LiDARColorMode selectedMode =
                colorMode == 0
                    ? LiDARColorMode::Range
                    : LiDARColorMode::Height;

            lidarVisualizer.setColorMode(
                selectedMode
            );

            std::printf(
                "[F1 LIDAR VIS] Colour mode: %s\n",
                colorModes[colorMode]
            );
        }

        ImGui::Separator();

        // ==========================================
        // Colour mode description
        // ==========================================

        if (colorMode == 0) {

            ImGui::TextWrapped(
                "Range colouring: distance from "
                "the LiDAR sensor."
            );

            ImGui::TextDisabled(
                "Red = Near | Blue = Far"
            );

        } else {

            ImGui::TextWrapped(
                "Height colouring: vertical elevation "
                "in world coordinates."
            );

            ImGui::TextDisabled(
                "Red = Low | Blue = High"
            );
        }

        // ==========================================
        // Runtime LiDAR point-size adjustment
        // ==========================================

        float pointSize = lidarVisualizer.pointSize();

        if (ImGui::SliderFloat(
                "Point size",
                &pointSize,
                1.0f,
                5.0f,
                "%.1f px")) {

            lidarVisualizer.setPointSize(pointSize);
        }

        if (ImGui::Button("Reset Point Size")) {

            lidarVisualizer.setPointSize(2.0f);
        }

        ImGui::TextDisabled(
            "Default point size: 2.0 pixels"
        );
        ImGui::Separator();

        // ==========================================
        // Visualization status
        // ==========================================

        if (visualizationEnabled) {

            ImGui::TextColored(
                ImVec4(0.2f, 1.0f, 0.3f, 1.0f),
                "Visualization: ACTIVE"
            );

        } else {

            ImGui::TextColored(
                ImVec4(1.0f, 0.6f, 0.2f, 1.0f),
                "Visualization: DISABLED"
            );
        }

        ImGui::TextDisabled(
            "Colour changes apply on the next scan."
        );

        ImGui::TextDisabled(
            "Sensor acquisition remains active."
        );

        ImGui::PopID();
    }

    void UpdateGui() {
        std::lock_guard<std::mutex> lock(controllerMutex);

        if (ImGui::CollapsingHeader(
                "IMU Telemetry",
                ImGuiTreeNodeFlags_DefaultOpen)) {

            const auto& imu = sensorManager.latestIMU();

            ImGui::Text(
                "IMU Status: %s",
                !sensorManager.imuAvailable()
                    ? "UNAVAILABLE"
                    : imu.valid ? "ACTIVE" : "WAITING"
            );

            ImGui::Text(
                "Target rate: %.1f Hz",
                sensorManager.imuFrequency()
            );

            ImGui::Text(
                "Measured rate: %.2f Hz",
                imuSampleInterval > 0.0
                    ? 1.0 / imuSampleInterval
                    : 0.0
            );

            ImGui::Text(
                "Sample interval: %.3f ms",
                imuSampleInterval * 1000.0
            );

            ImGui::Text(
                "Samples: %llu",
                static_cast<unsigned long long>(
                    sensorManager.imuSampleCount())
            );

            ImGui::Text(
                "Timestamp: %.3f s",
                imu.timestamp
            );

            ImGui::Separator();

            ImGui::TextUnformatted("CSV Recording");

            ImGui::Text(
                "Recording: %s",
                imuRecordingError
                    ? "ERROR"
                    : imuRecorder.isRecording()
                        ? "ACTIVE"
                        : "WAITING"
            );

            ImGui::Text(
                "Recorded samples: %llu",
                static_cast<unsigned long long>(
                    imuRecorder.recordedSamples())
            );

            ImGui::Text(
                "Recording duration: %.3f s",
                imuRecorder.isRecording()
                    ? imu.timestamp - imuRecordingStartTime
                    : 0.0
            );

            if (!imuRecorder.filename().empty()) {

                ImGui::TextWrapped(
                    "File: %s",
                    imuRecorder.filename().c_str()
                );
            }

            ImGui::Separator();

            ImGui::TextUnformatted("Accelerometer (m/s^2)");

            ImGui::Text("Ax: %+.5f", imu.linearAcceleration.x);
            ImGui::Text("Ay: %+.5f", imu.linearAcceleration.y);
            ImGui::Text("Az: %+.5f", imu.linearAcceleration.z);

            ImGui::Separator();

            ImGui::TextUnformatted("Gyroscope (rad/s)");

            ImGui::Text("Gx: %+.5f", imu.angularVelocity.x);
            ImGui::Text("Gy: %+.5f", imu.angularVelocity.y);
            ImGui::Text("Gz: %+.5f", imu.angularVelocity.z);

            ImGui::Separator();

            ImGui::Text(
                "Ground truth state: %s",
                imu.valid &&
                latestIMUGroundTruth.stateValid &&
                std::abs(
                    imu.timestamp -
                    latestIMUGroundTruth.timestamp
                ) < 1e-9
                    ? "AVAILABLE"
                    : "UNAVAILABLE"
            );

            ImGui::Text(
                "Wheel contacts: %s",
                imu.valid &&
                latestIMUGroundTruth.contactsValid &&
                std::abs(
                    imu.timestamp -
                    latestIMUGroundTruth.timestamp
                ) < 1e-9
                    ? "AVAILABLE"
                    : "UNAVAILABLE"
            );

            DrawIMUPlots();

            ImGui::Separator();
        }
        DrawWheelEncoderTelemetry();

        // LiDAR visualization controls.
        DrawLiDARVisualizationControls();

        bool autoEnabled = autonomousMode.load();

        if (ImGui::Checkbox("Autonomous Driving", &autoEnabled)) {
            manualSteering.store(0.0);
            manualTorque.store(0.0);
            autonomousMode.store(autoEnabled);
            if (autoEnabled) steeringTestMode.store(false);
        }

        ImGui::Text("MODE: %s", autoEnabled ? "AUTO" : "MANUAL");

        if (!autoEnabled) {
            bool testEnabled = steeringTestMode.load();

            if (ImGui::Checkbox(
                    "Automatic steering response test",
                    &testEnabled)) {
                steeringTestStart.store(simulationTime);
                steeringTestMode.store(testEnabled);
            }

            if (testEnabled) {
                ImGui::TextUnformatted(
                    "Test: 2s centre, 5s left, 5s centre"
                );
            }
        }

        ImGui::Separator();
        ImGui::TextUnformatted("Autonomous Controller");

        if (controllerManager.count() > 0) {
            const int current =
                static_cast<int>(controllerManager.selectedIndex());

            if (ImGui::BeginCombo(
                    "Controller",
                    controllerManager.name(current))) {

                for (std::size_t i = 0;
                     i < controllerManager.count(); ++i) {

                    const bool selected =
                        (i == controllerManager.selectedIndex());

                    if (ImGui::Selectable(
                            controllerManager.name(i), selected)) {
                        if (!autoEnabled &&
                            currentSpeed < 0.36) {

                            if (auto* dynamic =
                                dynamic_cast<DynamicMPCController*>(
                                    controllerManager.active())) {
                                dynamic->reset();
                            }

                            controllerManager.select(i);

                            dynamicWasActive = false;
                            dynamicEngaged = false;
                            dynamicFault = false;
                            lastDynamicTime = -1.0;
                        }
                    }

                    if (selected) {
                        ImGui::SetItemDefaultFocus();
                    }
                }

                ImGui::EndCombo();
            }
        }


        if (!autoEnabled) {
            const bool focused =
                ImGui::IsWindowFocused(
                    ImGuiFocusedFlags_RootAndChildWindows
                ) && !ImGui::GetIO().WantTextInput;

            const bool left = focused && ImGui::IsKeyDown(ImGuiKey_A);
            const bool right = focused && ImGui::IsKeyDown(ImGuiKey_D);
            const bool forward = focused && ImGui::IsKeyDown(ImGuiKey_W);
            const bool backward = focused && ImGui::IsKeyDown(ImGuiKey_S);

            const double steering =
                (left ? 0.25 : 0.0) - (right ? 0.25 : 0.0);

            const double torque =
                (forward ? 200.0 : 0.0) -
                (backward ? 100.0 : 0.0);

            manualSteering.store(steering);
            manualTorque.store(torque);

            ImGui::TextUnformatted("Click this panel, then use W/A/S/D");
            ImGui::Text("Steering command: %.2f rad", steering);
            ImGui::Text("Motor command: %.1f", torque);
        } else {
            manualSteering.store(0.0);
            manualTorque.store(0.0);
        }
        ImGui::Separator();

        ImGui::TextUnformatted(
            "Switch controllers in MANUAL mode while stationary."
        );

        if (auto* dynamic =
            dynamic_cast<DynamicMPCController*>(
                controllerManager.active())) {

            // DYNAMIC_MPC_SPEED_SLIDER_INSTALLED
            ImGui::Separator();
            ImGui::TextUnformatted("Dynamic MPC Speed Configuration");

            static float requestedSpeed = 4.0f;

            ImGui::SliderFloat(
                "Target Speed (m/s)",
                &requestedSpeed,
                4.0f,
                40.0f,
                "%.1f"
            );

            const bool applyRequestedSpeed =
                ImGui::IsItemDeactivatedAfterEdit();


            ImGui::Text(
                "Requested speed: %.1f km/h",
                requestedSpeed * 3.6f
            );

            if (applyRequestedSpeed) {
                dynamic->setTargetSpeed(
                    static_cast<double>(requestedSpeed)
                );

                std::printf(
                    "[DYNAMIC MPC] New target speed=%.2f m/s\n",
                    dynamic->targetSpeed()
                );
            }

            ImGui::Text(
                "Applied target: %.2f m/s",
                dynamic->targetSpeed()
            );

            ImGui::Separator();
            ImGui::TextUnformatted("Dynamic MPC Performance");

            ImGui::Text("Status: %s",
                !autoEnabled ? "INACTIVE" :
                dynamicFault ? "FAULT" :
                dynamicEngaged ? "OPTIMIZING" : "STARTUP");

            ImGui::Text("Target speed: %.2f m/s",
                dynamic->targetSpeed());

            ImGui::TextUnformatted("Horizon: 10 | Frequency: 10 Hz");

            ImGui::Text("Last update: %.3f ms",
                dynamic->lastSolveMs());

            ImGui::Text("Average update: %.3f ms",
                dynamic->averageSolveMs());

            ImGui::Text("Maximum update: %.3f ms",
                dynamic->maxSolveMs());

            ImGui::Text("Optimizations: %zu",
                dynamic->solveCount());

            ImGui::Text("Failures: %zu",
                dynamic->failureCount());

            ImGui::Text("Deadline misses: %zu",
                dynamic->deadlineMisses());

            ImGui::Separator();
        }

        ImGui::Text("Speed: %.2f km/h", currentSpeed);
        ImGui::Text("Cross-Track Error: %.3f m", currentCTE);
        ImGui::Text("Simulation Time: %.1f s", simulationTime);

        ImGui::Separator();
        ImGui::Text("LAPS COMPLETED: %d",
                    lapTracker ? lapTracker->completedLaps() : 0);

        if (lapTracker && lapTracker->timingStarted()) {
            ImGui::Text("CURRENT LAP: %.2f s",
                lapTracker->currentLapTime(simulationTime));
        } else {
            ImGui::TextUnformatted("CURRENT LAP: --");
        }

        if (lapTracker && lapTracker->completedLaps() > 0) {
            ImGui::Text("LAST LAP: %.2f s",
                lapTracker->lastLapTime());
            ImGui::Text("BEST LAP: %.2f s",
                lapTracker->bestLapTime());
        } else {
            ImGui::TextUnformatted("LAST LAP: --");
            ImGui::TextUnformatted("BEST LAP: --");
        }
    }

};

}  // namespace

mjPLUGIN_LIB_INIT(f1_racing) {
    static F1RacingPlugin controller;

    mujoco::studio::ModelPlugin plugin;
    plugin.name = "F1 Racing";
    plugin.data = &controller;

    plugin.post_model_loaded =
        [](mujoco::studio::ModelPlugin* self,
           const mjModel* model,
           const char* model_path) {
            auto* controller =
                static_cast<F1RacingPlugin*>(self->data);
            controller->OnModelLoaded(model);
        };

    plugin.pre_step =
        [](mujoco::studio::ModelPlugin* self,
           const mjModel* model,
           mjData* data) {
            auto* controller =
                static_cast<F1RacingPlugin*>(self->data);
            controller->PreStep(model, data);
        };

    plugin.post_step =
        [](mujoco::studio::ModelPlugin* self,
           const mjModel* model,
           mjData* data) {
            auto* controller =
                static_cast<F1RacingPlugin*>(self->data);
            controller->PostStep(model, data);
        };

    mujoco::studio::RegisterPlugin(plugin);

    mujoco::studio::GuiPlugin gui;
    gui.name = "F1 Telemetry";
    gui.data = &controller;
    gui.active = true;
    gui.update = [](mujoco::studio::GuiPlugin* self) {
        auto* controller =
            static_cast<F1RacingPlugin*>(self->data);
        controller->UpdateGui();
    };

    mujoco::studio::RegisterPlugin(gui);

}
