#include "MPCTrackReference.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>

MPCTrackReference::MPCTrackReference(
    const std::string& waypointFile,
    double rearAxleOffset
)
    : rearAxleOffset_(rearAxleOffset) {

    if (!std::isfinite(rearAxleOffset_) ||
        rearAxleOffset_ < 0.0) {
        throw std::invalid_argument(
            "Invalid rear axle offset"
        );
    }

    std::ifstream file(waypointFile);

    if (!file.is_open()) {
        throw std::runtime_error(
            "Cannot open MPC waypoint file: " + waypointFile
        );
    }

    std::string line;
    std::getline(file, line); // CSV header

    while (std::getline(file, line)) {
        if (line.empty()) continue;

        std::stringstream ss(line);
        std::string values[4];

        for (int i = 0; i < 4; ++i) {
            if (!std::getline(ss, values[i], ',')) {
                throw std::runtime_error(
                    "Malformed MPC waypoint: " + line
                );
            }
        }

        TrackWaypoint point{
            std::stod(values[0]),
            std::stod(values[1]),
            std::stod(values[2]),
            std::stod(values[3])
        };

        if (!std::isfinite(point.x) ||
            !std::isfinite(point.y) ||
            !std::isfinite(point.heading) ||
            !std::isfinite(point.s)) {
            throw std::runtime_error(
                "Non-finite MPC waypoint"
            );
        }

        waypoints_.push_back(point);
    }

    if (waypoints_.size() < 3) {
        throw std::runtime_error(
            "MPC requires at least three waypoints"
        );
    }

    // Normalise cumulative distance to begin at zero.
    const double initialS = waypoints_.front().s;

    for (auto& point : waypoints_) {
        point.s -= initialS;
    }

    // Cumulative distance must increase along the track.
    for (std::size_t i = 1; i < waypoints_.size(); ++i) {
        if (waypoints_[i].s <= waypoints_[i - 1].s) {
            throw std::runtime_error(
                "MPC waypoint distances must increase"
            );
        }
    }

    // Closing distance from final waypoint to first.
    const auto& first = waypoints_.front();
    const auto& last = waypoints_.back();

    const double closingDistance = std::hypot(
        first.x - last.x,
        first.y - last.y
    );

    trackLength_ = last.s + closingDistance;

    if (trackLength_ <= 0.0) {
        throw std::runtime_error(
            "Invalid MPC track length"
        );
    }
}

std::vector<MPCReference> MPCTrackReference::generate(
    const BicycleState& currentState,
    const MPCConfig& config,
    double targetSpeed,
    double diagnosticTime
) const {
    if (config.horizon <= 0 ||
        !std::isfinite(config.dt) ||
        config.dt <= 0.0 ||
        !std::isfinite(config.maxSpeed) ||
        config.maxSpeed <= 0.0 ||
        !std::isfinite(targetSpeed) ||
        targetSpeed < 0.0 ||
        targetSpeed > config.maxSpeed ||
        !std::isfinite(currentState.x) ||
        !std::isfinite(currentState.y) ||
        !std::isfinite(currentState.heading)) {
        throw std::invalid_argument(
            "Invalid MPC reference parameters"
        );
    }

    // The track represents the chassis racing line.
    // Convert current rear-axle position to chassis centre.
    const double chassisX =
        currentState.x +
        rearAxleOffset_ * std::cos(currentState.heading);

    const double chassisY =
        currentState.y +
        rearAxleOffset_ * std::sin(currentState.heading);

    // Find the nearest projection onto the closed track.
    double nearestS = 0.0;
    std::size_t nearestSegment = 0;
    double bestDistanceSquared =
        std::numeric_limits<double>::infinity();
    
    double nearestProjectedX = 0.0;
    double nearestProjectedY = 0.0;
    double nearestTangentHeading = 0.0;

    const std::size_t count = waypoints_.size();

    for (std::size_t i = 0; i < count; ++i) {
        const std::size_t next = (i + 1) % count;

        const auto& a = waypoints_[i];
        const auto& b = waypoints_[next];

        const double dx = b.x - a.x;
        const double dy = b.y - a.y;

        const double lengthSquared = dx * dx + dy * dy;

        if (lengthSquared < 1e-12) continue;

        const double t = std::clamp(
            ((chassisX - a.x) * dx +
             (chassisY - a.y) * dy) / lengthSquared,
            0.0,
            1.0
        );

        const double projectedX = a.x + t * dx;
        const double projectedY = a.y + t * dy;

        const double distanceSquared =
            std::pow(chassisX - projectedX, 2) +
            std::pow(chassisY - projectedY, 2);

        if (distanceSquared < bestDistanceSquared) {
            bestDistanceSquared = distanceSquared;
            nearestProjectedX = projectedX;
            nearestProjectedY = projectedY;
            nearestTangentHeading = std::atan2(dy, dx);

            const double endS =
                (next == 0) ? trackLength_ : b.s;

            nearestS = a.s + t * (endS - a.s);
            nearestSegment = i;
        }
    }

    if (!std::isfinite(bestDistanceSquared)) {
        throw std::runtime_error(
            "No valid MPC track segment"
        );
    }

    // Diagnostic-only: signed vehicle tracking errors.
    // Positive CTE means vehicle is left of track travel direction.
    // Negative CTE means vehicle is right of track travel direction.
    if (diagnosticTime >= 0.0) {
        const double tangentX = std::cos(nearestTangentHeading);
        const double tangentY = std::sin(nearestTangentHeading);

        const double errorX = chassisX - nearestProjectedX;
        const double errorY = chassisY - nearestProjectedY;

        const double signedCTE =
            tangentX * errorY - tangentY * errorX;

        const double signedHeadingError = std::atan2(
            std::sin(currentState.heading - nearestTangentHeading),
            std::cos(currentState.heading - nearestTangentHeading)
        );

        std::printf(
            "[MPC SIGNED TRACKING] t=%.3f "
            "nearest_s_m=%.4f "
            "signed_cte_m=%.6f "
            "signed_heading_error_rad=%.6f\n",
            diagnosticTime,
            nearestS,
            signedCTE,
            signedHeadingError
        );
    }

    // Compute a speed envelope along the full closed track.  This remains
    // deliberately conservative until vehicle tyre grip is measured.
    std::vector<double> speedProfile(count, targetSpeed);
    if (config.enableCurvatureSpeedPlanner) {
        if (!(config.maxLateralAcceleration > 0.0) ||
            !(config.maxPlannedAcceleration > 0.0) ||
            !(config.maxPlannedDeceleration > 0.0) ||
            !(config.curvatureEpsilon > 0.0)) {
            throw std::invalid_argument("Invalid MPC speed planner settings");
        }

        const auto wrapAngle = [](double a) {
            return std::atan2(std::sin(a), std::cos(a));
        };
        std::vector<double> rawCurvature(count, 0.0);
        std::vector<double> segmentDistance(count, 0.0);
        for (std::size_t i = 0; i < count; ++i) {
            const std::size_t previous = (i + count - 1) % count;
            const std::size_t next = (i + 1) % count;
            const double dsPrev = (i == 0)
                ? trackLength_ - waypoints_.back().s
                : waypoints_[i].s - waypoints_[previous].s;
            const double dsNext = (next == 0)
                ? trackLength_ - waypoints_[i].s
                : waypoints_[next].s - waypoints_[i].s;
            if (!(dsPrev > 1e-9) || !(dsNext > 1e-9)) {
                throw std::runtime_error("Degenerate MPC speed planner segment");
            }
            segmentDistance[i] = dsNext;
            rawCurvature[i] = std::abs(wrapAngle(
                waypoints_[next].heading - waypoints_[previous].heading
            )) / (dsPrev + dsNext);
        }

        // Five-waypoint neighbourhood: conservatively account for sharp
        // bends when curvature is distributed across waypoint samples.
        for (std::size_t i = 0; i < count; ++i) {
            double curvature = 0.0;
            for (int offset = -2; offset <= 2; ++offset) {
                const std::size_t j = static_cast<std::size_t>(
                    (static_cast<long long>(i) +
                     static_cast<long long>(count) + offset) %
                    static_cast<long long>(count)
                );
                curvature = std::max(curvature, rawCurvature[j]);
            }
            speedProfile[i] = std::min(targetSpeed, std::sqrt(
                config.maxLateralAcceleration /
                std::max(curvature, config.curvatureEpsilon)
            ));
        }

        // Closed-loop backward braking and forward acceleration feasibility.
        // Multiple sweeps carry constraints across the start/finish seam.
        for (int iteration = 0; iteration < 3; ++iteration) {
            for (std::size_t j = count; j-- > 0;) {
                const std::size_t next = (j + 1) % count;
                const double allowable = std::sqrt(
                    speedProfile[next] * speedProfile[next] +
                    2.0 * config.maxPlannedDeceleration * segmentDistance[j]
                );
                speedProfile[j] = std::min(speedProfile[j], allowable);
            }
            for (std::size_t j = 0; j < count; ++j) {
                const std::size_t previous = (j + count - 1) % count;
                const double allowable = std::sqrt(
                    speedProfile[previous] * speedProfile[previous] +
                    2.0 * config.maxPlannedAcceleration * segmentDistance[previous]
                );
                speedProfile[j] = std::min(speedProfile[j], allowable);
            }
        }
    }

    // Interpolate the speed envelope at any distance on the closed track.
    const auto [minIt, maxIt] =
    std::minmax_element(speedProfile.begin(), speedProfile.end());

    static int diagnosticCount = 0;

    if (diagnosticCount++ < 3) {
        std::printf(
            "[MPC SPEED PROFILE] configured_max=%.3f "
            "profile_min=%.3f profile_max=%.3f\n",
            config.maxSpeed,
            *minIt,
            *maxIt
        );
        
    }
    const auto plannedSpeedAt = [&](double distanceS) {
        const double wrappedS = std::fmod(distanceS, trackLength_);
        auto upper = std::upper_bound(
            waypoints_.begin(), waypoints_.end(), wrappedS,
            [](double s, const TrackWaypoint& point) { return s < point.s; }
        );
        const std::size_t index = (upper == waypoints_.begin()) ? 0
            : static_cast<std::size_t>(upper - waypoints_.begin() - 1);
        const std::size_t next = (index + 1) % count;
        const double endS = (next == 0) ? trackLength_ : waypoints_[next].s;
        const double length = endS - waypoints_[index].s;
        const double fraction = length > 1e-12
            ? std::clamp((wrappedS - waypoints_[index].s) / length, 0.0, 1.0)
            : 0.0;
        return speedProfile[index] +
            fraction * (speedProfile[next] - speedProfile[index]);
    };


    std::vector<MPCReference> references;
    references.reserve(config.horizon);

    double futureS = nearestS;
    double firstReferenceS = nearestS;

    // Start reference progression from the actual vehicle speed.
    double referenceVelocity = std::clamp(
        currentState.speed,
        0.0,
        targetSpeed
    );

    for (int k = 0; k < config.horizon; ++k) {

        const double availableSpeed =
            plannedSpeedAt(futureS);

        // Respect the maximum planned acceleration.
        const double nextReferenceVelocity = std::min(
            availableSpeed,
            referenceVelocity +
                config.maxPlannedAcceleration * config.dt
        );

        // Integrate reference distance using average speed.
        futureS +=
            0.5 * (referenceVelocity + nextReferenceVelocity)
            * config.dt;

        referenceVelocity = nextReferenceVelocity;

        const double referenceS =
            std::fmod(futureS, trackLength_);

        if (k == 0) {
            firstReferenceS = referenceS;
        }

        // Find the segment containing referenceS.
        auto upper = std::upper_bound(
            waypoints_.begin(),
            waypoints_.end(),
            referenceS,
            [](double s, const TrackWaypoint& point) {
                return s < point.s;
            }
        );

        std::size_t index;

        if (upper == waypoints_.begin()) {
            index = 0;
        } else {
            index = static_cast<std::size_t>(
                upper - waypoints_.begin() - 1
            );
        }

        const std::size_t next = (index + 1) % count;

        const auto& a = waypoints_[index];
        const auto& b = waypoints_[next];

        const double endS =
            (next == 0) ? trackLength_ : b.s;

        const double segmentLength = endS - a.s;

        const double t = segmentLength > 1e-12
            ? std::clamp(
                (referenceS - a.s) / segmentLength,
                0.0,
                1.0
            )
            : 0.0;

        // Linear interpolation of track position.
        const double chassisRefX =
            a.x + t * (b.x - a.x);

        const double chassisRefY =
            a.y + t * (b.y - a.y);

        // Interpolate heading via the shortest angle.
        const double headingDifference = std::atan2(
            std::sin(b.heading - a.heading),
            std::cos(b.heading - a.heading)
        );

        const double heading =
            a.heading + t * headingDifference;

        // Convert chassis reference to rear axle.
        const double rearX =
            chassisRefX -
            rearAxleOffset_ * std::cos(heading);

        const double rearY =
            chassisRefY -
            rearAxleOffset_ * std::sin(heading);

        references.push_back({
            rearX,
            rearY,
            std::atan2(std::sin(heading), std::cos(heading)),
            referenceVelocity
        });
    }

    // Read-only diagnostic for the problem corner.
    // Only the actual MPC update supplies diagnosticTime.
    if (diagnosticTime >= 12.5 &&
        diagnosticTime <= 15.5 &&
        !references.empty()) {

        const auto& firstRef = references.front();
        const auto& lastRef = references.back();

        const double firstS = firstReferenceS;
        
        const auto& a = waypoints_[nearestSegment];

        const auto& b =
            waypoints_[(nearestSegment + 1) % waypoints_.size()];

        const double chordHeading =
            std::atan2(b.y - a.y, b.x - a.x);

        const double headingMismatch =
            std::atan2(
                std::sin(firstRef.heading - chordHeading),
                std::cos(firstRef.heading - chordHeading)
            );

        std::fprintf(
            stderr,
            "[MPC PATH GEOMETRY] "
            "t=%.3f nearestS=%.4f segment=%zu "
            "waypointA_heading=%.5f "
            "waypointB_heading=%.5f "
            "chord_heading=%.5f "
            "first_ref_heading=%.5f "
            "heading_mismatch=%.5f\n",
            diagnosticTime,
            nearestS,
            nearestSegment,
            a.heading,
            b.heading,
            chordHeading,
            firstRef.heading,
            headingMismatch
        );
    }

    return references;
}
