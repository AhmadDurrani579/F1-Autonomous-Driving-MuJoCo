
#include <thread>
#include <vector>
#include <cstdlib>
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include "LiDARSensor.h"
#include "ExactForwardCorridorProbe.h"

#include <cmath>
#include <chrono>
#include <algorithm>
#include <exception>

bool LiDARSensor::initialize(
    const mjModel* model,
    const LiDARConfig& config,
    std::string& error)
{
    reset();
    error.clear();

    if (model == nullptr) {
        error = "LiDAR received a null MuJoCo model";
        lastError_ = error;
        return false;
    }

    if (!config.validate(error)) {
        lastError_ = error;
        return false;
    }

    if (!config.enabled) {
        error = "LiDAR is disabled";
        lastError_ = error;
        return false;
    }

    model_ = model;

    try {
        config_ = config;

        if (!resolveMountingSite(error)) {
            reset();
            lastError_ = error;
            return false;
        }

        if (!scanPattern_.initialize(
                config_.scanning, error)) {
            reset();
            lastError_ = error;
            return false;
        }

        if (!configureGeometryFilter(error)) {
            reset();
            lastError_ = error;
            return false;
        }

        allocateBuffers();

        // Load once per forward sensor lifecycle. Do not query or change the
        // live planner's map from the asynchronous acquisition thread.
        const char* route=std::getenv("F1_ADAPTIVE_ROUTE_PROBE");
        const char* file=std::getenv("F1_AVOIDANCE_TRACK_CORRIDOR");
        if(config_.hardware.model=="Virtual Forward 32" && route &&
           std::strcmp(route,"1")==0 && file && *file){
            auto map=std::make_unique<f1::TrackCorridorPrior>();
            try {
                if(map->loadFile(file))cruiseRoute_=std::move(map);
            } catch(const std::exception&) {
                cruiseRoute_.reset();
            }
            std::printf("[F1 ROUTE PROBE] map_loaded=%d\n",int(bool(cruiseRoute_)));
        }

        initialized_ = true;

        return true;
    }
    catch (const std::exception& exception) {
        error = "LiDAR initialization failed: " +
                std::string(exception.what());

        reset();
        lastError_ = error;

        return false;
    }
}

bool LiDARSensor::resolveMountingSite(
    std::string& error)
{
    siteId_ = mj_name2id(
        model_,
        mjOBJ_SITE,
        config_.hardware.siteName.c_str()
    );

    if (siteId_ < 0) {
        error = "LiDAR mounting site not found: " +
                config_.hardware.siteName;

        return false;
    }

    bodyId_ = model_->site_bodyid[siteId_];

    if (bodyId_ < 0 || bodyId_ >= model_->nbody) {
        error = "Invalid LiDAR mounting body";
        return false;
    }

    return true;
}

void LiDARSensor::allocateBuffers()
{
    const std::size_t count =
        scanPattern_.rayCount();

    worldDirections_.resize(count * 3);

    rayDistances_.resize(count, -1.0);

    geometryIds_.resize(count, -1);
}

void LiDARSensor::reset()
{

    for (auto& rayData : parallelRayData_) {
        rayData.reset();
    }


    initialized_ = false;
    latestScanPose_ = LiDARScanPose{};
    model_ = nullptr;

    siteId_ = -1;
    bodyId_ = -1;

    scanPattern_.reset();
    cruiseRoute_.reset();

    worldDirections_.clear();
    rayDistances_.clear();
    geometryIds_.clear();

    geometryGroups_.fill(0);

    sampleCount_ = 0;

    lastError_.clear();
}

bool LiDARSensor::isInitialized() const
{
    return initialized_;
}

std::uint64_t LiDARSensor::sampleCount() const
{
    return sampleCount_;
}

double LiDARSensor::frequency() const
{
    return config_.scanning.frequencyHz;
}

std::size_t LiDARSensor::rayCount() const
{
    return scanPattern_.rayCount();
}

const LiDARConfig& LiDARSensor::config() const
{
    return config_;
}

const std::string& LiDARSensor::lastError() const
{
    return lastError_;
}

bool LiDARSensor::configureGeometryFilter(
    std::string& error)
{
    // Include every geometry group initially.
    geometryGroups_.fill(1);

    // Optional visual-only geometry exclusion.
    // Group 2 contains detailed visual meshes.
    // Physical obstacles remain in groups 0, 1, 3 and 4.

    const char* visualFilter =
        std::getenv("F1_LIDAR_VISUAL_FILTER");

    if (visualFilter != nullptr &&
        std::string(visualFilter) == "1") {

        constexpr int visualOnlyGroup = 2;

        geometryGroups_[visualOnlyGroup] = 0;
    }


    if (!config_.filtering.excludeEgoVehicle) {
        return true;
    }

    constexpr int egoGroup = 5;

    // Verify that group 5 exists.
    if (egoGroup >= mjNGROUP) {
        error = "Invalid ego vehicle geometry group";
        return false;
    }

    // Resolve the root body of our vehicle.
    const int egoBodyId = mj_name2id(
        model_,
        mjOBJ_BODY,
        "chassis"
    );

    if (egoBodyId <= 0) {
        error = "Ego vehicle chassis body not found";
        return false;
    }

    // Validate every geometry in the model.
    for (int geomId = 0;
         geomId < model_->ngeom;
         ++geomId) {

        int currentBody =
            model_->geom_bodyid[geomId];

        bool belongsToEgo = false;

        // Traverse the body hierarchy.
        while (currentBody > 0) {

            if (currentBody == egoBodyId) {
                belongsToEgo = true;
                break;
            }

            currentBody =
                model_->body_parentid[currentBody];
        }

        const int group =
            model_->geom_group[geomId];

        // Every ego geometry must belong to group 5.
        if (belongsToEgo && group != egoGroup) {
            error =
                "Ego vehicle geometry is not in group 5. "
                "Geometry ID: " +
                std::to_string(geomId);

            return false;
        }

        // No environment geometry should use group 5.
        if (!belongsToEgo && group == egoGroup) {
            error =
                "Non-ego geometry found in group 5. "
                "Geometry ID: " +
                std::to_string(geomId);

            return false;
        }
    }

    // Exclude all ego vehicle geometries.
    geometryGroups_[egoGroup] = 0;

    return true;
}

bool LiDARSensor::transformDirections(
    const mjData* data)
{
    if (data == nullptr || siteId_ < 0) {
        lastError_ = "Invalid LiDAR transformation state";
        return false;
    }

    const mjtNum* rotation =
        data->site_xmat + 9 * siteId_;

    // Validate the rotation matrix.
    for (int i = 0; i < 9; ++i) {
        if (!std::isfinite(rotation[i])) {
            lastError_ = "Invalid LiDAR rotation matrix";
            return false;
        }
    }

    const auto& localDirections =
        scanPattern_.directions();

    if (worldDirections_.size() !=
        localDirections.size() * 3) {

        lastError_ = "LiDAR direction buffer size mismatch";
        return false;
    }

    for (std::size_t i = 0;
         i < localDirections.size();
         ++i) {

        const auto& direction = localDirections[i];

        const std::size_t offset = i * 3;

        worldDirections_[offset] =
            rotation[0] * direction.x +
            rotation[1] * direction.y +
            rotation[2] * direction.z;

        worldDirections_[offset + 1] =
            rotation[3] * direction.x +
            rotation[4] * direction.y +
            rotation[5] * direction.z;

        worldDirections_[offset + 2] =
            rotation[6] * direction.x +
            rotation[7] * direction.y +
            rotation[8] * direction.z;
    }

    return true;
}

bool LiDARSensor::performRaycasting(mjData* data)
{
    if (model_ == nullptr ||
        data == nullptr ||
        siteId_ < 0) {

        lastError_ = "Invalid LiDAR raycasting state";
        return false;
    }

    const std::size_t count =
        scanPattern_.rayCount();

    if (count == 0 ||
        worldDirections_.size() != count * 3 ||
        rayDistances_.size() != count ||
        geometryIds_.size() != count) {

        lastError_ = "Invalid LiDAR raycasting buffers";
        return false;
    }

    // Retrieve LiDAR position in world coordinates.

    const mjtNum* origin =
        data->site_xpos + 3 * siteId_;

    // Validate sensor origin.

    for (int i = 0; i < 3; ++i) {
        if (!std::isfinite(origin[i])) {

            lastError_ = "Invalid LiDAR origin";
            return false;
        }
    }

    // Reset acquisition buffers.

    std::fill(
        rayDistances_.begin(),
        rayDistances_.end(),
        -1.0
    );

    std::fill(
        geometryIds_.begin(),
        geometryIds_.end(),
        -1
    );

    // Perform batch raycasting.

    
const char* parallelEnv =
        std::getenv("F1_LIDAR_PARALLEL_RAYS");

    const bool useParallel =
        parallelEnv &&
        std::strcmp(parallelEnv, "1") == 0 &&
        count >= 4;

    auto castBatch = [&](mjData* rayData,
                         std::size_t begin,
                         std::size_t end) {

        mj_multiRay(
            model_,
            rayData,
            origin,
            worldDirections_.data() + 3 * begin,
            geometryGroups_.data(),
            1,
            -1,
            geometryIds_.data() + begin,
            rayDistances_.data() + begin,
            nullptr,
            static_cast<int>(end - begin),
            static_cast<mjtNum>(config_.range.maxM)
        );
    };

    if (!useParallel) {

        castBatch(data, 0, count);

    } else {

        constexpr std::size_t workers = 4;

        // Allocate private data once per sensor lifecycle.

        for (auto& rayData : parallelRayData_) {

            if (!rayData) {
                rayData.reset(mj_makeData(model_));
            }

            if (!rayData) {
                lastError_ =
                    "Parallel raycasting allocation failed";
                return false;
            }

            // All batches use the identical physics snapshot.
            mj_copyData(
                rayData.get(),
                model_,
                data
            );
        }

        if (sampleCount_ == 0) {
            std::printf(
                "[F1 LIDAR PARALLEL] "
                "workers=4 rays=%zu\n",
                count
            );
        }

        // Each thread writes to a disjoint output range.
        // jthread provides automatic joining.

        std::vector<std::jthread> threads;
        threads.reserve(workers - 1);

        for (std::size_t w = 1; w < workers; ++w) {

            const std::size_t begin =
                count * w / workers;

            const std::size_t end =
                count * (w + 1) / workers;

            mjData* rayData =
                parallelRayData_[w - 1].get();

            threads.emplace_back(
                [&, rayData, begin, end]() {
                    castBatch(rayData, begin, end);
                }
            );
        }

        // Existing acquisition thread handles batch zero.

        castBatch(data, 0, count / workers);

        // Finish all batches before generating point cloud.

        for (auto& thread : threads) {
            thread.join();
        }
    }


    return true;
}
void LiDARSensor::generatePointCloud(
    LiDARData& measurement)
{
    const auto& directions =
        scanPattern_.directions();

    const std::size_t count =
        scanPattern_.rayCount();

    const std::size_t horizontalSamples =
        scanPattern_.horizontalSamples();

    const double minRange = config_.range.minM;
    const double maxRange = config_.range.maxM;

    // Prepare measurement buffers.

    measurement.points.clear();

    measurement.points.reserve(count);

    measurement.ranges.assign(count, -1.0f);

    measurement.rayStatuses.assign(
        count,
        LiDARRayStatus::Unknown
    );

    measurement.rayMinimumRangeM = minRange;

    measurement.rayMaximumRangeM = maxRange;

    // Store scan dimensions.

    measurement.verticalChannels =
        scanPattern_.verticalChannels();

    measurement.horizontalSamples =
        scanPattern_.horizontalSamples();

    measurement.totalRays = count;

    // Process every laser return.

    for (std::size_t i = 0; i < count; ++i) {

        const double distance = rayDistances_[i];

        measurement.rayStatuses[i] =

            LiDARRayClassifier::classify(

                distance,

                geometryIds_[i],

                static_cast<std::size_t>(model_->ngeom),

                minRange,

                maxRange
            );

        // Reject invalid measurements.

        if (!std::isfinite(distance) ||
            distance < 0.0 ||
            distance < minRange ||
            distance > maxRange ||
            geometryIds_[i] < 0) {

            continue;
        }

        const auto& direction = directions[i];

        LiDARPoint point;

        // Generate local XYZ coordinates.

        point.x = static_cast<float>(
            distance * direction.x
        );

        point.y = static_cast<float>(
            distance * direction.y
        );

        point.z = static_cast<float>(
            distance * direction.z
        );

        point.range = static_cast<float>(distance);

        // Recover ring and column indices.

        point.ring = static_cast<std::uint16_t>(
            i / horizontalSamples
        );

        point.column = static_cast<std::uint16_t>(
            i % horizontalSamples
        );

        // Store organized range measurement.

        measurement.ranges[i] = point.range;

        // Store valid 3D point.

        measurement.points.push_back(point);
    }

    measurement.validPoints =
        measurement.points.size();
}

bool LiDARSensor::read(
    mjData* data,
    double timestamp,
    LiDARData& measurement)
{
    latestScanPose_ = LiDARScanPose{};
    lastError_.clear();

    // Invalidate previous measurement while retaining capacity.

    measurement.valid = false;
    measurement.forwardPoints.clear();
    measurement.forwardRanges.clear();
    measurement.forwardRayStatuses.clear();
    measurement.forwardMaxRange=0;
    measurement.corridorProbe={};
    measurement.forwardRayCount = 0;
    measurement.forwardValid = false;
    measurement.points.clear();
    measurement.ranges.clear();
    measurement.rayStatuses.clear();
    measurement.rayMinimumRangeM = 0.0;
    measurement.rayMaximumRangeM = 0.0;

    measurement.timestamp = timestamp;
    measurement.sequence = 0;
    measurement.totalRays = 0;
    measurement.validPoints = 0;
    measurement.verticalChannels = 0;
    measurement.horizontalSamples = 0;
    measurement.acquisitionTimeMs = 0.0;

    // Validate sensor state.

    if (!initialized_ || model_ == nullptr) {
        lastError_ = "LiDAR sensor is not initialized";
        return false;
    }

    if (data == nullptr) {
        lastError_ = "LiDAR received null simulation data";
        return false;
    }

    if (!std::isfinite(timestamp)) {
        lastError_ = "Invalid LiDAR timestamp";
        return false;
    }

    const auto startTime =
        std::chrono::steady_clock::now();

    try {
        measurement.frameId =
            config_.hardware.frameId;

        // Step 1: Transform local directions.

        if (!transformDirections(data)) {
            return false;
        }

        // Step 2: Acquire laser measurements.

        if (!performRaycasting(data)) {
            return false;
        }

        // Step 3: Generate local point cloud.

        generatePointCloud(measurement);

        // Capture the same immutable sensor pose before the optional exact
        // long-range ray batch. Include the extra work in acquisition timing.
        const bool poseOK=captureScanPose(data,timestamp);
        const auto* adaptive=std::getenv("F1_ADAPTIVE_CRUISE");
        const auto* extended=std::getenv("F1_ADAPTIVE_LONG_RANGE");
        if(config_.hardware.model=="Virtual Forward 32" && adaptive &&
           std::strcmp(adaptive,"1")==0 && extended && std::strcmp(extended,"1")==0){
            measurement.corridorProbe.requested=true;
            measurement.corridorProbe.stop=CorridorProbeStop::Invalid;
            if(poseOK){
                using Probe=f1::ExactForwardCorridorProbe;
                const auto* route=std::getenv("F1_ADAPTIVE_ROUTE_PROBE");
                const bool routeRequested=route && std::strcmp(route,"1")==0;
                const auto p=routeRequested
                    ? (cruiseRoute_ ? Probe::routePattern<mjtNum>(latestScanPose_,config_.range.maxM,*cruiseRoute_)
                                    : Probe::Pattern<mjtNum>{})
                    : Probe::pattern<mjtNum>(latestScanPose_,config_.range.maxM);
                if(p.count){
                    std::array<mjtNum,Probe::kMaxRays> distances{};
                    std::array<int,Probe::kMaxRays> ids{};
                    distances.fill(-1);ids.fill(-1);
                    mj_multiRay(model_,data,data->site_xpos+3*siteId_,p.directions.data(),
                        geometryGroups_.data(),1,-1,ids.data(),distances.data(),nullptr,
                        static_cast<int>(p.count),static_cast<mjtNum>(config_.range.maxM));
                    measurement.corridorProbe=Probe::evaluate(p,distances,ids,model_->ngeom);
                }
            }
        }

        // Step 4: Calculate acquisition duration.

        const auto endTime =
            std::chrono::steady_clock::now();

        measurement.acquisitionTimeMs =
            std::chrono::duration<double, std::milli>(
                endTime - startTime
            ).count();

        // Step 5: Finalize measurement.

        measurement.sequence = ++sampleCount_;
        measurement.valid = true;
        if (!poseOK) latestScanPose_.valid = false;
        return true;
    }
    catch (const std::exception& exception) {

        measurement.valid = false;
        measurement.points.clear();
        measurement.ranges.clear();
        measurement.rayStatuses.clear();
        measurement.rayMinimumRangeM = 0.0;
        measurement.rayMaximumRangeM = 0.0;
        measurement.validPoints = 0;
        measurement.totalRays = 0;

        lastError_ =
            "LiDAR acquisition failed: " +
            std::string(exception.what());

        return false;
    }
}

bool LiDARSensor::captureScanPose(
    const mjData* data,
    double timestamp)
{
    latestScanPose_ = LiDARScanPose{};

    if (!data ||
        !model_ ||
        siteId_ < 0 ||
        siteId_ >= model_->nsite ||
        !std::isfinite(timestamp)) {

        return false;
    }

    // ==========================================
    // LiDAR world position
    // ==========================================

    const mjtNum* position =
        data->site_xpos + 3 * siteId_;

    // ==========================================
    // LiDAR world rotation
    // Row-major 3x3 rotation matrix
    // ==========================================

    const mjtNum* rotation =
        data->site_xmat + 9 * siteId_;

    // ==========================================
    // Validate and copy position
    // ==========================================

    for (int i = 0; i < 3; ++i) {

        if (!std::isfinite(position[i])) {
            return false;
        }

        latestScanPose_.position[i] =
            static_cast<double>(position[i]);
    }

    // ==========================================
    // Validate and copy rotation
    // ==========================================

    for (int i = 0; i < 9; ++i) {

        if (!std::isfinite(rotation[i])) {
            return false;
        }

        latestScanPose_.rotation[i] =
            static_cast<double>(rotation[i]);
    }

    latestScanPose_.timestamp = timestamp;

    latestScanPose_.valid = true;

    return true;
}