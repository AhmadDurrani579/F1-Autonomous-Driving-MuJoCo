#pragma once

#include "PointCloudConverter.h"
#include "ROIFilter.h"
#include "VoxelFilter.h"
#include "GroundSegmenter.h"
#include "GroundSurfaceReconstructor.h"
#include "RoadCorridorEstimator.h"
#include "TemporalBoundaryTracker.h"
#include "CurvedCorridorEstimator.h"
#include "SplineCorridorEstimator.h"
#include "TemporalCorridorStabilizer.h"
#include "CorridorHysteresisSelector.h"
#include "CorridorPersistence.h"
#include "PersistentCorridorMap.h"
#include "CorridorMapValidator.h"
#include "CorridorMapExtractor.h"
#include "HybridCorridorSelector.h"
#include "ObstacleClusterer.h"
#include <cstddef>
#include <cstdint>

struct PerceptionConfig
{
    ROIConfig roi;
    VoxelConfig voxel;
    GroundConfig ground;

    // Obstacle clustering configuration.
    ClusterConfig clustering;
};

struct PerceptionStatistics
{
    std::size_t inputPoints = 0;
    std::size_t convertedPoints = 0;
    std::size_t roiPoints = 0;
    std::size_t voxelPoints = 0;

    // Ground segmentation statistics.

    std::size_t groundPoints = 0;
    std::size_t nonGroundPoints = 0;

    double groundPercentage = 0.0;

    bool groundDetected = false;

    // Obstacle clustering statistics.

    std::size_t clusterCount = 0;
    std::size_t clusteredPoints = 0;
    std::size_t unclusteredPoints = 0;

    bool clusteringValid = false;

    double clusteringTimeMs = 0.0;

    // Processing latency.

    double conversionTimeMs = 0.0;
    double roiTimeMs = 0.0;
    double voxelTimeMs = 0.0;
    double groundTimeMs = 0.0;
    double totalTimeMs = 0.0;

    // Original scan metadata.

    double timestamp = 0.0;
    std::uint64_t sequence = 0;

    bool valid = false;
};
class LiDARPerception
{
public:

    const GroundSurfaceMesh&
        getGroundSurface() const;

    const RoadCorridorResult&
        getRoadCorridor() const;

    const CurvedCorridorResult&
        getCurvedCorridor() const;

    const SplineCorridorResult&
        getSplineCorridor() const;

    bool isSplineCorridorSelected() const;

    const CorridorSelectionStatistics&
        getCorridorSelectionStatistics() const;

    const CorridorStabilizationStatistics&
        getCorridorStabilizationStatistics() const;

    const CorridorPersistenceStatistics&
        getCorridorPersistenceStatistics() const;

    const GroundSurfaceMesh&
        getStabilizedCorridor() const;

    bool isCorridorStabilizationActive() const;

    bool isFreshCorridorValid() const;

    double getStabilizedCorridorCoverage() const;

    bool isHybridCorridorActive() const
    {
        return hybridCorridorActive_;
    }

    const HybridCorridorStatistics&
    getHybridCorridorStatistics() const
    {
        return hybridCorridorSelector_.statistics();
    }

    const GroundSurfaceMesh&
    getHybridCorridor() const
    {
        return hybridCorridor_;
    }

    double getHybridProcessingMs() const
    {
        return hybridProcessingMs_;
    }

    bool isPersistentCorridorMapActive() const
    {
        return persistentMapActive_;
    }

    const CorridorMapStatistics&
    getPersistentCorridorMapStatistics() const
    {
        return persistentCorridorMap_.statistics();
    }

    const CorridorMapValidationStatistics&
    getCorridorMapValidationStatistics() const
    {
        return corridorMapValidator_.statistics();
    }

    const CorridorMapExtractionResult&
    getCorridorMapResult() const
    {
        return corridorMapResult_;
    }

    std::size_t getMapRemovedSections() const
    {
        return mapRemovedSections_;
    }

    double getMapTotalProcessingMs() const
    {
        return mapTotalProcessingMs_;
    }

private:

    void resetPersistentCorridorMap();

    void updateHybridCorridor(
        double timestamp
    );


    void updatePersistentCorridorMap(
        const GroundSurfaceMesh& fresh,
        const BoundaryTrackingPose& pose,
        const GroundStatistics& ground
    );

public:


private:

    void updateCorridorStabilization(
        const BoundaryTrackingPose& pose,
        const GroundStatistics& ground
    );

public:



    const CurvedCorridorResult&
        getCurvedBaseline() const;

    const CurvedHistoryStatistics&
        getCurvedHistoryStatistics() const;


    const GroundSurfaceMesh&
        getSelectedCorridorMesh() const;

    bool isCurvedCorridorSelected() const;




    using PointCloud = PointCloudConverter::PointCloud;

    LiDARPerception();

    bool initialize(const PerceptionConfig& config);

    bool process(
        const LiDARData& measurement,
        const BoundaryTrackingPose& trackingPose = {}
    );

    const BoundaryTrackingStatistics&
        getBoundaryTrackingStatistics() const;

    void reset();

    bool isInitialized() const;

    const PointCloud& getRawCloud() const;

    const PointCloud& getROICloud() const;

    const PointCloud& getFilteredCloud() const;

    const PerceptionStatistics& statistics() const;

    const PointCloud& getGroundCloud() const;

    const PointCloud& getNonGroundCloud() const;

    const std::vector<ObstacleCluster>&
        getClusters() const;

private:

    bool initialized_ = false;

    PerceptionConfig config_;

    PerceptionStatistics statistics_;

    ROIFilter roiFilter_;

    VoxelFilter voxelFilter_;

    PointCloud::Ptr rawCloud_;

    PointCloud::Ptr roiCloud_;

    PointCloud::Ptr filteredCloud_;

    GroundSegmenter groundSegmenter_;

    GroundSurfaceReconstructor
        groundSurfaceReconstructor_;

    GroundSurfaceMesh groundSurface_;

    RoadCorridorEstimator
        roadCorridorEstimator_;

    RoadCorridorResult roadCorridor_;

    CurvedCorridorEstimator curvedCorridorEstimator_;

    CurvedCorridorResult curvedCorridor_;

    SplineCorridorEstimator splineCorridorEstimator_;

    SplineCorridorResult splineCorridor_;

    CorridorHysteresisSelector corridorSelector_;

    TemporalCorridorStabilizer corridorStabilizer_;

    CorridorPersistence corridorPersistence_;

    PersistentCorridorMap persistentCorridorMap_;

    CorridorMapValidator corridorMapValidator_;

    CorridorMapExtractor corridorMapExtractor_;

    HybridCorridorSelector hybridCorridorSelector_;

    GroundSurfaceMesh hybridCorridor_;

    bool hybridCorridorActive_ = false;

    double hybridProcessingMs_ = 0.0;


    CorridorMapExtractionResult corridorMapResult_;

    std::vector<ValidatedCorridorObservation>
        validatedMapObservations_;

    std::vector<std::size_t>
        rejectedMapIndices_;

    std::size_t mapRemovedSections_ = 0;

    double mapTotalProcessingMs_ = 0.0;

    bool persistentMapActive_ = false;


    GroundSurfaceMesh stabilizedCorridor_;

    bool stabilizationActive_ = false;

    bool stabilizationFreshValid_ = false;

    double stabilizationCoverage_ = 0.0;

    bool splineCorridorSelected_ = false;

    CurvedCorridorResult curvedBaseline_;

    CurvedBoundaryHistory curvedBoundaryHistory_;

    bool curvedCorridorSelected_ = false;

    TemporalBoundaryTracker boundaryTracker_;


    PointCloud::Ptr groundCloud_;

    PointCloud::Ptr nonGroundCloud_;

    ObstacleClusterer obstacleClusterer_;

    std::vector<ObstacleCluster> clusters_;
    
};