#include "CorridorCoverage.h"
#include "../geometry/FlatMapGroundResidual.h"
#include "../planning/Phase68Config.h"
#include <utility>
#include <algorithm>
#include <cstring>
#include <cstdlib>
#include <cmath>
#include <cstdio>
#include "LiDARPerception.h"

#include <chrono>

// ==============================================
// Constructor
// ==============================================

LiDARPerception::LiDARPerception()
    : rawCloud_(pcl::make_shared<PointCloud>()),
      roiCloud_(pcl::make_shared<PointCloud>()),
      filteredCloud_(pcl::make_shared<PointCloud>()),
      groundCloud_(pcl::make_shared<PointCloud>()),
      nonGroundCloud_(pcl::make_shared<PointCloud>())
{
}

// ==============================================
// Initialize perception pipeline
// ==============================================

bool LiDARPerception::initialize(
    const PerceptionConfig& config)
{

    corridorSelector_.reset();

    corridorStabilizer_.reset();

    corridorPersistence_.reset();
    resetPersistentCorridorMap();


    curvedBoundaryHistory_.reset();


    // New perception session.
    boundaryTracker_.reset();

    initialized_ = false;

    reset();

    if (!roiFilter_.initialize(config.roi)) {
        return false;
    }

    if (!voxelFilter_.initialize(config.voxel)) {
        return false;
    }

    if (!groundSegmenter_.initialize(config.ground)) {
        return false;
    }

    if (!obstacleClusterer_.initialize(
            config.clustering)) {

        return false;
    }

    config_ = config;

    initialized_ = true;

    return true;
}

// ==============================================
// Process LiDAR measurement
// ==============================================

bool LiDARPerception::process(
    const LiDARData& measurement,
    const BoundaryTrackingPose& trackingPose)
{
    // Clear results from the previous scan.

    reset();

    // Validate initialization.

    if (!initialized_) {
        return false;
    }

    using Clock = std::chrono::steady_clock;

    const auto startTime = Clock::now();

    // Record original point count.

    statistics_.inputPoints =
        measurement.points.size() + measurement.forwardPoints.size();

    // ==========================================
    // Stage 1: Point cloud conversion
    // ==========================================

    const auto conversionStart = Clock::now();

    if (!PointCloudConverter::convert(
            measurement,
            *rawCloud_)) {

        reset();

        return false;
    }

    statistics_.convertedPoints =
        rawCloud_->size();

    statistics_.conversionTimeMs =
        std::chrono::duration<double, std::milli>(
            Clock::now() - conversionStart
        ).count();

    // ==========================================
    // Stage 2: ROI filtering
    // ==========================================

    if (!roiFilter_.filter(
            rawCloud_,
            *roiCloud_)) {

        reset();

        return false;
    }

    statistics_.roiPoints =
        roiCloud_->size();

    statistics_.roiTimeMs =
        roiFilter_.statistics().processingTimeMs;

    // ==========================================
    // Stage 3: Voxel grid downsampling
    // ==========================================

    if (!voxelFilter_.filter(
            roiCloud_,
            *filteredCloud_)) {

        reset();

        return false;
    }

    statistics_.voxelPoints =
        filteredCloud_->size();

    statistics_.voxelTimeMs =
        voxelFilter_.statistics().processingTimeMs;

    
    // ==============================================
    // Stage 4: Ground segmentation
    // ==============================================

    if (!groundSegmenter_.segment(
            filteredCloud_,
            *groundCloud_,
            *nonGroundCloud_)) {

        reset();

        return false;
    }

    const auto& groundStats =
        groundSegmenter_.statistics();

    statistics_.groundPoints =
        groundStats.groundPoints;

    statistics_.nonGroundPoints =
        groundStats.nonGroundPoints;

    statistics_.groundPercentage =
        groundStats.groundPercentage;

    statistics_.groundDetected =
        groundStats.groundDetected;

    statistics_.groundTimeMs =
        groundStats.processingTimeMs;

    // ==========================================
    // F1_GROUND_SURFACE_RECONSTRUCTION
    // ==========================================

    const auto& groundModel =
        groundSegmenter_.statistics();


    if (!groundModel.groundDetected) {

        corridorSelector_.reset();

        corridorStabilizer_.reset();

        corridorPersistence_.reset();
        resetPersistentCorridorMap();


        curvedBoundaryHistory_.reset();
    }

    if (!groundModel.groundDetected) {

        boundaryTracker_.reset();
    }

    if (groundModel.groundDetected) {

        groundSurfaceReconstructor_.reconstruct(
            *groundCloud_,
            groundModel,
            groundSurface_
        );

        // F1_ROAD_CORRIDOR_ESTIMATION


        // F1_SPLINE_CORRIDOR_INTEGRATION

        static const bool splineEnabled = []() {

            const char* value =
                std::getenv(
                    "F1_LIDAR_SPLINE_CORRIDOR"
                );

            return value &&
                std::strcmp(value, "1") == 0;
        }();

        if (splineEnabled) {

            splineCorridorEstimator_.estimate(

                *nonGroundCloud_,

                groundModel,

                splineCorridor_
            );
        }

        // F1_CURVED_CORRIDOR_INTEGRATION

        static const bool curvedEnabled = []() {

            const char* value =
                std::getenv(
                    "F1_LIDAR_CURVED_CORRIDOR"
                );

            return value &&
                std::strcmp(value, "1") == 0;
        }();

        if (curvedEnabled) {

            // F1_CURVED_HISTORY_INTEGRATION

            static const bool temporalEnabled = []() {

                const char* value =
                    std::getenv(
                        "F1_LIDAR_CURVED_TEMPORAL"
                    );

                return value &&
                    std::strcmp(value, "1") == 0;
            }();

            BoundaryTrackingPose curvedPose =
                trackingPose;

            curvedPose.valid =
                curvedPose.valid &&
                std::isfinite(curvedPose.timestamp) &&
                std::abs(
                    curvedPose.timestamp -
                    measurement.timestamp
                ) <= 1e-9;

            if (temporalEnabled) {

                // Preserve the original curved
                // estimator as a same-scan baseline.

                curvedCorridorEstimator_.estimate(
                    *nonGroundCloud_,
                    groundModel,
                    curvedBaseline_
                );

                const bool historyReady =
                    curvedBoundaryHistory_.project(
                        curvedPose
                    );

                if (historyReady) {

                    curvedCorridorEstimator_.estimate(
                        *nonGroundCloud_,
                        groundModel,
                        curvedCorridor_,
                        curvedBoundaryHistory_.projected(),
                        true
                    );

                } else {

                    curvedCorridorEstimator_.estimate(
                        *nonGroundCloud_,
                        groundModel,
                        curvedCorridor_,
                        {},
                        true
                    );
                }

                // Remember only original measured
                // boundaries, never recovered ones.

                if (historyReady &&
                    curvedCorridor_.valid) {

                    curvedBoundaryHistory_.remember(
                        curvedCorridor_.observations,
                        curvedPose
                    );
                }

            } else {

                curvedBoundaryHistory_.reset();

                curvedCorridorEstimator_.estimate(
                    *nonGroundCloud_,
                    groundModel,
                    curvedCorridor_
                );
            }
        }

        // F1_TEMPORAL_TRACKER_INTEGRATION

        BoundaryTrackingPose pose = trackingPose;

        // Reject poses that do not belong
        // to the current LiDAR measurement.

        pose.valid =
            pose.valid &&
            std::isfinite(pose.timestamp) &&
            std::abs(
                pose.timestamp -
                measurement.timestamp
            ) <= 1e-9;

        const bool trackingReady =
            boundaryTracker_.project(pose);

        std::vector<RoadBoundarySample>
            observedBoundaries;

        roadCorridorEstimator_.estimate(
            *nonGroundCloud_,
            groundModel,
            roadCorridor_,

            [&](std::vector<RoadBoundarySample>&
                    boundaries)
            {
                // Save original observations
                // BEFORE temporal fusion and
                // spatial interpolation.

                observedBoundaries = boundaries;

                if (trackingReady) {

                    boundaryTracker_.fuse(
                        boundaries
                    );
                }
            }
        );


        // F1_CURVED_CORRIDOR_SELECTION
        // F1_SHORT_VALID_CORRIDOR
        //
        // Prefer the curved representation
        // when it is valid and sufficiently
        // supported. Otherwise preserve the
        // validated Cartesian fallback.

        curvedCorridorSelected_ =
            curvedEnabled &&
            (curvedCorridor_.valid ||
             curvedBaseline_.valid) &&

            std::max(
                curvedCorridor_.valid
                    ? curvedCorridor_.forwardCoverage
                    : 0.0,
                curvedBaseline_.valid
                    ? curvedBaseline_.forwardCoverage
                    : 0.0
            ) >=
                (
                    roadCorridor_.statistics.valid
                        ? 6.0
                        : 1.9
                ) &&
            (
                !roadCorridor_.statistics.valid ||

                std::max(
                    curvedCorridor_.valid
                        ? curvedCorridor_.forwardCoverage
                        : 0.0,
                    curvedBaseline_.valid
                        ? curvedBaseline_.forwardCoverage
                        : 0.0
                ) >=
                    roadCorridor_.statistics
                        .forwardCoverage - 2.0
            );

        // F1_SPLINE_CORRIDOR_SELECTION

        double fallbackCoverage = 0.0;

        if (roadCorridor_.statistics.valid) {

            fallbackCoverage =
                roadCorridor_.statistics
                    .forwardCoverage;
        }

        if (curvedCorridor_.valid) {

            fallbackCoverage = std::max(

                fallbackCoverage,

                curvedCorridor_
                    .forwardCoverage
            );
        }

        if (curvedBaseline_.valid) {

            fallbackCoverage = std::max(

                fallbackCoverage,

                curvedBaseline_
                    .forwardCoverage
            );
        }

        const bool splineGeometryValid =

            splineCorridor_.valid &&

            splineCorridor_.mesh.statistics.valid &&

            splineCorridor_.sections.size() >= 2 &&

            !splineCorridor_.mesh.indices.empty();

        // Require a meaningful improvement
        // before replacing existing estimators.

        splineCorridorSelected_ =

            splineEnabled &&

            splineGeometryValid &&

            splineCorridor_.forwardCoverage >= 1.9 &&

            splineCorridor_.forwardCoverage >=

                fallbackCoverage + 1.0;

        // F1_CORRIDOR_STABILIZATION_INTEGRATION

        BoundaryTrackingPose stabilizationPose =
            trackingPose;

        stabilizationPose.valid =

            stabilizationPose.valid &&

            std::isfinite(
                stabilizationPose.timestamp
            ) &&

            std::abs(

                stabilizationPose.timestamp -

                measurement.timestamp

            ) <= 1e-9;

        updateCorridorStabilization(

            stabilizationPose,

            groundModel
        );

        // Only remember original measurements.
        // Recovered or interpolated boundaries
        // cannot refresh their own history.

        if (trackingReady &&
            !observedBoundaries.empty()) {

            boundaryTracker_.remember(
                observedBoundaries,
                groundModel,
                pose
            );
        }

    }


    // ==========================================
    // Stage 5: Euclidean obstacle clustering
    // ==========================================

    // Do not report valid obstacles when
    // ground segmentation is unreliable.

    if (statistics_.groundDetected) {

        if (!obstacleClusterer_.extract(
                nonGroundCloud_,
                clusters_)) {

            reset();

            return false;
        }

        const auto& clusterStats =
            obstacleClusterer_.statistics();

        std::size_t roadResidualGroups=0, roadResidualPoints=0;
        const char* flatMode=std::getenv("F1_PHASE68_FLAT_MONZA_GROUND");
        const char* track=std::getenv("F1_TRACK");
        if (f1::Phase68Config::enabled() && flatMode &&
            std::strcmp(flatMode,"1")==0 && track && std::strcmp(track,"monza")==0) {
            f1::ObstacleScanPose pose{};
            pose.position=trackingPose.position;pose.rotation=trackingPose.rotation;
            pose.timestamp=trackingPose.timestamp;pose.sequence=measurement.sequence;
            pose.valid=trackingPose.valid &&
                std::abs(trackingPose.timestamp-measurement.timestamp)<=1e-9;
            const auto removed=f1::FlatMapGroundResidual::removeConfirmed(
                *groundCloud_,*nonGroundCloud_,pose,clusters_);
            roadResidualGroups=removed.groups;
            roadResidualPoints=removed.points;
            if (roadResidualGroups>0) {
                std::printf("[F1 FLAT ROAD RESIDUAL] t=%.3f groups=%zu points=%zu band=%.3f extended_groups=%zu\n",
                    measurement.timestamp,roadResidualGroups,roadResidualPoints,
                    f1::FlatMapGroundResidual::band,removed.extendedGroups);
            }
        }

        statistics_.clusterCount =
            clusters_.size();

        statistics_.clusteredPoints =
            clusterStats.clusteredPoints - roadResidualPoints;

        statistics_.unclusteredPoints =
            clusterStats.unclusteredPoints + roadResidualPoints;

        statistics_.clusteringTimeMs =
            clusterStats.processingTimeMs;

        statistics_.clusteringValid =
            clusterStats.valid;

    } else {

        clusters_.clear();

        statistics_.unclusteredPoints =
            nonGroundCloud_->size();

        statistics_.clusteringValid = false;
    }


    // ==========================================
    // Preserve original LiDAR scan metadata
    // ==========================================

    statistics_.timestamp =
        measurement.timestamp;

    statistics_.sequence =
        measurement.sequence;

    // ==========================================
    // Calculate total processing latency
    // ==========================================

    statistics_.totalTimeMs =
        std::chrono::duration<double, std::milli>(
            Clock::now() - startTime
        ).count();

    // Mark perception result as valid.

    statistics_.valid = true;

    return true;
}

// ==============================================
// Reset perception results
// ==============================================

void LiDARPerception::reset()
{

    curvedCorridor_ = CurvedCorridorResult{};

    splineCorridor_ = SplineCorridorResult{};

    stabilizedCorridor_ = GroundSurfaceMesh{};

    hybridCorridor_ =
        GroundSurfaceMesh{};

    hybridCorridorActive_ = false;

    hybridProcessingMs_ = 0.0;


    corridorMapResult_ =
        CorridorMapExtractionResult{};

    persistentMapActive_ = false;

    mapRemovedSections_ = 0;

    mapTotalProcessingMs_ = 0.0;


    stabilizationActive_ = false;

    stabilizationFreshValid_ = false;

    stabilizationCoverage_ = 0.0;

    splineCorridorSelected_ = false;

    curvedBaseline_ = CurvedCorridorResult{};

    curvedCorridorSelected_ = false;


    roadCorridor_.boundaries.clear();

    roadCorridor_.mesh.vertices.clear();
    roadCorridor_.mesh.indices.clear();

    roadCorridor_.mesh.statistics =
        GroundSurfaceStatistics{};

    roadCorridor_.statistics =
        RoadCorridorStatistics{};


    groundSurface_.vertices.clear();
    groundSurface_.indices.clear();

    groundSurface_.statistics =
        GroundSurfaceStatistics{};

    const auto clearCloud = [](PointCloud& cloud)
    {
        cloud.clear();

        cloud.header = pcl::PCLHeader{};

        cloud.width = 0;
        cloud.height = 1;

        cloud.is_dense = true;
    };

    clearCloud(*rawCloud_);
    clearCloud(*roiCloud_);
    clearCloud(*filteredCloud_);
    clearCloud(*groundCloud_);
    clearCloud(*nonGroundCloud_);

    clusters_.clear();

    statistics_ = PerceptionStatistics{};
}

// ==============================================
// Initialization status
// ==============================================

bool LiDARPerception::isInitialized() const
{
    return initialized_;
}

// ==============================================
// Return converted raw point cloud
// ==============================================

const LiDARPerception::PointCloud&
LiDARPerception::getRawCloud() const
{
    return *rawCloud_;
}

// ==============================================
// Return ROI-filtered point cloud
// ==============================================

const LiDARPerception::PointCloud&
LiDARPerception::getROICloud() const
{
    return *roiCloud_;
}

// ==============================================
// Return voxel-downsampled point cloud
// ==============================================

const LiDARPerception::PointCloud&
LiDARPerception::getFilteredCloud() const
{
    return *filteredCloud_;
}

// ==============================================
// Return perception statistics
// ==============================================

const PerceptionStatistics&
LiDARPerception::statistics() const
{
    return statistics_;
}

const LiDARPerception::PointCloud&
LiDARPerception::getGroundCloud() const
{
    return *groundCloud_;
}

const LiDARPerception::PointCloud&
LiDARPerception::getNonGroundCloud() const
{
    return *nonGroundCloud_;
}

// ==============================================
// Return obstacles detected in the latest scan
// ==============================================

const std::vector<ObstacleCluster>&
LiDARPerception::getClusters() const
{
    return clusters_;
}


const GroundSurfaceMesh&
LiDARPerception::getGroundSurface() const
{
    return groundSurface_;
}


const RoadCorridorResult&
LiDARPerception::getRoadCorridor() const
{
    return roadCorridor_;
}


const BoundaryTrackingStatistics&
LiDARPerception::getBoundaryTrackingStatistics() const
{
    return boundaryTracker_.statistics();
}


const CurvedCorridorResult&
LiDARPerception::getCurvedCorridor() const
{
    return curvedCorridor_;
}


const GroundSurfaceMesh&
LiDARPerception::getSelectedCorridorMesh() const
{

    // F1_HYBRID_CORRIDOR_RENDER_SELECTION

    if (hybridCorridorActive_) {

        return hybridCorridor_;
    }


    if (stabilizationActive_) {

        return stabilizedCorridor_;
    }


    if (splineCorridorSelected_) {

        return splineCorridor_.mesh;
    }

    if (curvedCorridorSelected_) {

        if (curvedBaseline_.valid &&
            (!curvedCorridor_.valid ||
             curvedBaseline_.forwardCoverage >
                 curvedCorridor_.forwardCoverage)) {

            return curvedBaseline_.mesh;
        }

        return curvedCorridor_.mesh;
    }

    return roadCorridor_.mesh;
}


bool LiDARPerception::isCurvedCorridorSelected() const
{
    return curvedCorridorSelected_;
}


const CurvedCorridorResult&
LiDARPerception::getCurvedBaseline() const
{
    return curvedBaseline_;
}


const CurvedHistoryStatistics&
LiDARPerception::getCurvedHistoryStatistics() const
{
    return curvedBoundaryHistory_.statistics();
}


const SplineCorridorResult&
LiDARPerception::getSplineCorridor() const
{
    return splineCorridor_;
}


bool LiDARPerception::isSplineCorridorSelected() const
{
    return splineCorridorSelected_;
}


void LiDARPerception::updateCorridorStabilization(

    const BoundaryTrackingPose& pose,

    const GroundStatistics& ground)
{
    static const bool enabled = []() {

        const char* value =
            std::getenv(
                "F1_LIDAR_STABLE_CORRIDOR"
            );

        return value &&
            std::strcmp(value, "1") == 0;
    }();

    if (!enabled) {

        corridorSelector_.reset();

        corridorStabilizer_.reset();

        corridorPersistence_.reset();
        resetPersistentCorridorMap();

        return;
    }

    if (!pose.valid ||
        !ground.groundDetected) {

        corridorSelector_.reset();

        corridorStabilizer_.reset();

        corridorPersistence_.reset();
        resetPersistentCorridorMap();

        return;
    }

    stabilizationActive_ = true;

    const CorridorHysteresisSelector::Candidates
        candidates = {{

        {
            CorridorSource::CARTESIAN,

            &roadCorridor_.mesh,

            CorridorCoverage::forward(
                roadCorridor_.mesh
            ),

            roadCorridor_.statistics.valid
        },

        {
            CorridorSource::CURVED_BASELINE,

            &curvedBaseline_.mesh,

            CorridorCoverage::forward(
                curvedBaseline_.mesh
            ),

            curvedBaseline_.valid
        },

        {
            CorridorSource::CURVED_TEMPORAL,

            &curvedCorridor_.mesh,

            CorridorCoverage::forward(
                curvedCorridor_.mesh
            ),

            curvedCorridor_.valid
        },

        {
            CorridorSource::SPLINE,

            &splineCorridor_.mesh,

            CorridorCoverage::forward(
                splineCorridor_.mesh
            ),

            splineCorridor_.valid
        }

    }};

    // ======================================
    // A. Persistent estimator selection
    // ======================================

    const auto selected =
        corridorSelector_.select(

            candidates,

            pose.timestamp
        );

    GroundSurfaceMesh empty;

    const auto& fresh =

        selected.valid && selected.mesh

            ? *selected.mesh

            : empty;

    stabilizationFreshValid_ =
        fresh.statistics.valid;

    // F1_PERSISTENT_MAP_INTEGRATION

    GroundSurfaceMesh emptyMapInput;

    const GroundSurfaceMesh* mapInput =
        &emptyMapInput;

    const double baselineCoverage =

        curvedBaseline_.valid

        ? CorridorCoverage::forward(
            curvedBaseline_.mesh
        )

        : 0.0;

    const double splineCoverage =

        splineCorridor_.valid

        ? CorridorCoverage::forward(
            splineCorridor_.mesh
        )

        : 0.0;

    // Never feed stabilizedCorridor_ or
    // persisted historical geometry into
    // the observation map.

    if (baselineCoverage > 0.0 &&
        baselineCoverage >= splineCoverage) {

        mapInput = &curvedBaseline_.mesh;

    } else if (splineCoverage > 0.0) {

        mapInput = &splineCorridor_.mesh;
    }

    updatePersistentCorridorMap(

        *mapInput,

        pose,

        ground
    );


    // ======================================
    // B. Smooth fresh geometry only
    // ======================================

    GroundSurfaceMesh smoothed;

    corridorStabilizer_.update(

        fresh,

        pose,

        smoothed
    );

    // ======================================
    // C. Independent historical persistence
    // ======================================

    GroundSurfaceMesh persisted;

    corridorPersistence_.update(

        fresh,

        pose,

        *nonGroundCloud_,

        ground,

        persisted
    );

    const auto& persistenceStats =
        corridorPersistence_.statistics();

    // ======================================
    // D. Select final visual output
    // ======================================

    if (persisted.statistics.valid &&

        (
            persistenceStats.extended ||

            persistenceStats.historicalOnly
        )) {

        // Never feed historical output back
        // into either history buffer.

        stabilizedCorridor_ =
            std::move(persisted);

    } else if (smoothed.statistics.valid) {

        stabilizedCorridor_ =
            std::move(smoothed);

    } else if (fresh.statistics.valid) {

        stabilizedCorridor_ = fresh;
    }

    // ======================================
    // E. Calculate displayed mesh arc length
    // ======================================

    // F1_UNIFIED_CORRIDOR_COVERAGE

    stabilizationCoverage_ =
        CorridorCoverage::forward(
            stabilizedCorridor_
        );

    // F1_HYBRID_CORRIDOR_INTEGRATION

    updateHybridCorridor(
        pose.timestamp
    );


}


const CorridorSelectionStatistics&
LiDARPerception::getCorridorSelectionStatistics() const
{
    return corridorSelector_.statistics();
}


const CorridorStabilizationStatistics&
LiDARPerception::getCorridorStabilizationStatistics() const
{
    return corridorStabilizer_.statistics();
}


const CorridorPersistenceStatistics&
LiDARPerception::getCorridorPersistenceStatistics() const
{
    return corridorPersistence_.statistics();
}


const GroundSurfaceMesh&
LiDARPerception::getStabilizedCorridor() const
{
    return stabilizedCorridor_;
}


bool LiDARPerception::isCorridorStabilizationActive() const
{
    return stabilizationActive_;
}


bool LiDARPerception::isFreshCorridorValid() const
{
    return stabilizationFreshValid_;
}


double LiDARPerception::getStabilizedCorridorCoverage() const
{
    return stabilizationCoverage_;
}



void LiDARPerception::resetPersistentCorridorMap()
{

    hybridCorridorSelector_.reset();

    hybridCorridor_ =
        GroundSurfaceMesh{};

    hybridCorridorActive_ = false;

    hybridProcessingMs_ = 0.0;

    persistentCorridorMap_.reset();

    corridorMapValidator_ =
        CorridorMapValidator{};

    corridorMapResult_ =
        CorridorMapExtractionResult{};

    validatedMapObservations_.clear();

    rejectedMapIndices_.clear();

    mapRemovedSections_ = 0;

    mapTotalProcessingMs_ = 0.0;

    persistentMapActive_ = false;
}


void LiDARPerception::updatePersistentCorridorMap(

    const GroundSurfaceMesh& fresh,

    const BoundaryTrackingPose& pose,

    const GroundStatistics& ground)
{
    static const bool enabled = []() {

        const char* value =
            std::getenv(
                "F1_LIDAR_PERSISTENT_MAP"
            );

        return value &&
            std::strcmp(value, "1") == 0;
    }();

    if (!enabled) {

        return;
    }

    if (!pose.valid ||
        !ground.groundDetected ||
        !nonGroundCloud_) {

        resetPersistentCorridorMap();

        return;
    }

    using Clock =
        std::chrono::steady_clock;

    const auto started = Clock::now();

    persistentMapActive_ = true;

    // ======================================
    // A. Update world-coordinate observations
    // ======================================

    persistentCorridorMap_.update(

        fresh,

        pose
    );

    // ======================================
    // B. Validate against current LiDAR
    // ======================================

    corridorMapValidator_.validate(

        persistentCorridorMap_.observations(),

        pose,

        *nonGroundCloud_,

        ground,

        validatedMapObservations_,

        rejectedMapIndices_
    );

    // ======================================
    // C. Permanently remove contradictions
    // ======================================

    mapRemovedSections_ =

        persistentCorridorMap_.removeRejected(

            rejectedMapIndices_
        );

    // ======================================
    // D. Extract connected local corridor
    // ======================================

    corridorMapExtractor_.extract(

        validatedMapObservations_,

        *nonGroundCloud_,

        ground,

        corridorMapResult_
    );

    // ======================================
    // E. Record complete pipeline cost
    // ======================================

    mapTotalProcessingMs_ =

        std::chrono::duration<
            double, std::milli
        >(

            Clock::now() - started

        ).count();

    // SHADOW MODE:
    //
    // Do not replace stabilizedCorridor_.
    // Do not change getSelectedCorridorMesh().
    // Do not publish map geometry to MPC.
}



void LiDARPerception::updateHybridCorridor(
    double timestamp)
{
    static const bool enabled = []() {

        const char* value =
            std::getenv(
                "F1_LIDAR_HYBRID_CORRIDOR"
            );

        return value &&
            std::strcmp(value, "1") == 0;
    }();

    if (!enabled) {

        return;
    }

    using Clock =
        std::chrono::steady_clock;

    const auto started =
        Clock::now();

    // Never consume stale map output.

    const CorridorMapExtractionResult emptyMap{};

    const auto& currentMap =

        persistentMapActive_

            ? corridorMapResult_

            : emptyMap;

    hybridCorridorActive_ = true;

    hybridCorridorSelector_.select(

        stabilizedCorridor_,

        currentMap,

        timestamp,

        hybridCorridor_
    );

    hybridProcessingMs_ =

        std::chrono::duration<
            double, std::milli
        >(
            Clock::now() - started
        ).count();

    // Do not feed hybrid output back
    // into either observation history.
}

