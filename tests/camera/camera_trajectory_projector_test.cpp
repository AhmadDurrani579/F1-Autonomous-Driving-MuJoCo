#include "visualization/CameraTrajectoryProjector.h"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>

using namespace f1;

constexpr double pi =
    3.14159265358979323846;

void check(bool condition, const char* message)
{
    if (!condition) {

        std::cerr << "FAIL: "
                  << message << '\n';

        std::exit(EXIT_FAILURE);
    }

    std::cout << "PASS: "
              << message << '\n';
}

bool near(double a, double b)
{
    return std::abs(a - b) < 1e-6;
}

// ============================================================
// Simulated front RGB camera
// ============================================================

CameraProjectionPose createCamera()
{
    CameraProjectionPose camera{};

    camera.position = {
        0.55, 0.0, 1.35
    };

    // Camera looking along vehicle positive X.
    // Equivalent to XML:
    // xyaxes="0 -1 0 0 0 1"

    camera.rotation = {
         0.0, 0.0, -1.0,
        -1.0, 0.0,  0.0,
         0.0, 1.0,  0.0
    };

    camera.width = 1920;
    camera.height = 1080;

    camera.verticalFovDeg = 45.0;

    camera.valid = true;

    return camera;
}

// ============================================================
// Synthetic straight MPC prediction
// ============================================================

MPCPredictionSnapshot createStraightPrediction()
{
    MPCPredictionSnapshot prediction{};

    prediction.timestamp = 10.0;
    prediction.sequence = 1;

    prediction.dt = 0.1;

    prediction.stateCount = 11;
    prediction.valid = true;

    for (std::size_t i = 0;
         i < prediction.stateCount;
         ++i) {

        auto& state = prediction.states[i];

        state.x = 2.0 * i;
        state.y = 0.0;

        state.heading = 0.0;

        state.vx = 20.0;

        state.time =
            prediction.dt * i;
    }

    return prediction;
}

// ============================================================
// Synthetic curved MPC prediction
// ============================================================

MPCPredictionSnapshot createCurvedPrediction(
    bool turnLeft)
{
    auto prediction =
        createStraightPrediction();

    const double direction =
        turnLeft ? 1.0 : -1.0;

    constexpr double radius = 20.0;

    for (std::size_t i = 0;
         i < prediction.stateCount;
         ++i) {

        const double angle = 0.05 * i;

        auto& state = prediction.states[i];

        state.x =
            radius * std::sin(angle);

        state.y =
            direction * radius *
            (1.0 - std::cos(angle));

        state.heading =
            direction * angle;
    }

    return prediction;
}

// ============================================================
// Image coordinate validation
// ============================================================

bool imagePointValid(
    const CameraImagePoint& point)
{
    return
        std::isfinite(point.u) &&
        std::isfinite(point.v) &&
        point.u >= 0.0 &&
        point.u <= 1.0 &&
        point.v >= 0.0 &&
        point.v <= 1.0;
}

bool projectionCoordinatesValid(
    const CameraTrajectoryProjection& result)
{
    for (std::size_t i = 0;
         i < result.leftCount;
         ++i) {

        if (!imagePointValid(
                result.left[i].start) ||

            !imagePointValid(
                result.left[i].end)) {

            return false;
        }
    }

    for (std::size_t i = 0;
         i < result.rightCount;
         ++i) {

        if (!imagePointValid(
                result.right[i].start) ||

            !imagePointValid(
                result.right[i].end)) {

            return false;
        }
    }

    return true;
}

// ============================================================
// Main validation
// ============================================================

int main()
{
    std::cout
        << "\n===== CAMERA TRAJECTORY "
        << "PROJECTION VALIDATION =====\n\n";

    const auto camera = createCamera();

    const auto prediction =
        createStraightPrediction();

    CameraTrajectoryProjection straight{};

    // --------------------------------------------------------
    // Test 1: Straight trajectory
    // --------------------------------------------------------

    check(
        CameraTrajectoryProjector::project(
            prediction,
            camera,
            10.0,
            straight
        ),
        "Straight trajectory projection"
    );

    check(
        straight.leftCount > 0 &&
        straight.rightCount > 0,
        "Both guidelines generated"
    );

    check(
        straight.leftCount ==
            straight.rightCount,
        "Symmetric guideline sample counts"
    );

    bool symmetric = true;

    for (std::size_t i = 0;
         i < straight.leftCount;
         ++i) {

        const auto& left = straight.left[i];
        const auto& right = straight.right[i];

        if (!near(
                left.start.u + right.start.u,
                1.0) ||

            !near(
                left.end.u + right.end.u,
                1.0) ||

            !near(left.start.v, right.start.v) ||

            !near(left.end.v, right.end.v)) {

            symmetric = false;

            break;
        }
    }

    check(
        symmetric,
        "Straight perspective symmetry"
    );

    const auto leftNear =
        straight.left[0].start;

    const auto rightNear =
        straight.right[0].start;

    const auto leftFar =
        straight.left[
            straight.leftCount - 1
        ].end;

    const auto rightFar =
        straight.right[
            straight.rightCount - 1
        ].end;

    check(
        leftNear.u < 0.5 &&
        rightNear.u > 0.5,
        "Correct left/right orientation"
    );

    check(
        (rightFar.u - leftFar.u) <
        (rightNear.u - leftNear.u),
        "Perspective convergence"
    );

    check(
        leftFar.v < leftNear.v,
        "Distant trajectory approaches horizon"
    );

    check(
        projectionCoordinatesValid(straight),
        "Straight image coordinates valid"
    );

    // --------------------------------------------------------
    // Test 2: Left curve
    // --------------------------------------------------------

    CameraTrajectoryProjection leftCurve{};

    check(
        CameraTrajectoryProjector::project(
            createCurvedPrediction(true),
            camera,
            10.0,
            leftCurve
        ),
        "Left curve projection"
    );

    check(
        leftCurve.leftCount > 0 &&
        leftCurve.rightCount > 0,
        "Both left-turn guidelines visible"
    );

    const double leftTurnCentre = 0.5 * (
        leftCurve.left[
            leftCurve.leftCount - 1
        ].end.u +

        leftCurve.right[
            leftCurve.rightCount - 1
        ].end.u
    );

    check(
        leftTurnCentre < 0.5,
        "Left curve moves towards image left"
    );

    check(
        projectionCoordinatesValid(leftCurve),
        "Left curve image coordinates valid"
    );

    // --------------------------------------------------------
    // Test 3: Right curve
    // --------------------------------------------------------

    CameraTrajectoryProjection rightCurve{};

    check(
        CameraTrajectoryProjector::project(
            createCurvedPrediction(false),
            camera,
            10.0,
            rightCurve
        ),
        "Right curve projection"
    );

    check(
        rightCurve.leftCount > 0 &&
        rightCurve.rightCount > 0,
        "Both right-turn guidelines visible"
    );

    const double rightTurnCentre = 0.5 * (
        rightCurve.left[
            rightCurve.leftCount - 1
        ].end.u +

        rightCurve.right[
            rightCurve.rightCount - 1
        ].end.u
    );

    check(
        rightTurnCentre > 0.5,
        "Right curve moves towards image right"
    );

    check(
        near(
            leftTurnCentre + rightTurnCentre,
            1.0
        ),
        "Left/right curvature symmetry"
    );

    check(
        projectionCoordinatesValid(rightCurve),
        "Right curve image coordinates valid"
    );

    // --------------------------------------------------------
    // Test 4: Camera/world coordinate transformation
    // --------------------------------------------------------

    auto rotatedCamera = camera;

    rotatedCamera.position = {
        0.0, 0.55, 1.35
    };

    rotatedCamera.rotation = {
        1.0, 0.0,  0.0,
        0.0, 0.0, -1.0,
        0.0, 1.0,  0.0
    };

    auto rotatedPrediction = prediction;

    for (std::size_t i = 0;
         i < rotatedPrediction.stateCount;
         ++i) {

        auto& state =
            rotatedPrediction.states[i];

        state.y = state.x;
        state.x = 0.0;

        state.heading = pi / 2.0;
    }

    CameraTrajectoryProjection rotated{};

    check(
        CameraTrajectoryProjector::project(
            rotatedPrediction,
            rotatedCamera,
            10.0,
            rotated
        ),
        "Rotated world projection"
    );

    check(
        rotated.leftCount ==
            straight.leftCount &&

        near(
            rotated.left[0].start.u,
            straight.left[0].start.u
        ) &&

        near(
            rotated.left[0].start.v,
            straight.left[0].start.v
        ),
        "Camera rotation invariance"
    );

    // --------------------------------------------------------
    // Test 5: Field-of-view clipping
    // --------------------------------------------------------

    check(
        near(straight.left[0].start.v, 1.0),
        "Near-ground segment clipped at image boundary"
    );

    auto behind = prediction;

    for (std::size_t i = 0;
         i < behind.stateCount;
         ++i) {

        behind.states[i].x = -30.0 - i;
    }

    CameraTrajectoryProjection rejected{};

    check(
        !CameraTrajectoryProjector::project(
            behind,
            camera,
            10.0,
            rejected
        ),
        "Trajectory behind camera rejected"
    );

    // --------------------------------------------------------
    // Test 6: Invalid and stale inputs
    // --------------------------------------------------------

    check(
        !CameraTrajectoryProjector::project(
            prediction,
            camera,
            11.0,
            rejected
        ),
        "Stale MPC prediction rejected"
    );

    auto invalidCamera = camera;

    invalidCamera.valid = false;

    check(
        !CameraTrajectoryProjector::project(
            prediction,
            invalidCamera,
            10.0,
            rejected
        ),
        "Invalid camera rejected"
    );

    invalidCamera = camera;
    invalidCamera.verticalFovDeg = 0.0;

    check(
        !CameraTrajectoryProjector::project(
            prediction,
            invalidCamera,
            10.0,
            rejected
        ),
        "Invalid camera field of view rejected"
    );

    auto invalidPrediction = prediction;

    invalidPrediction.stateCount =
        invalidPrediction.states.size() + 1;

    check(
        !CameraTrajectoryProjector::project(
            invalidPrediction,
            camera,
            10.0,
            rejected
        ),
        "Invalid prediction state count rejected"
    );

    invalidPrediction = prediction;

    invalidPrediction.states[3].x =
        std::numeric_limits<double>::quiet_NaN();

    check(
        !CameraTrajectoryProjector::project(
            invalidPrediction,
            camera,
            10.0,
            rejected
        ),
        "Non-finite prediction rejected"
    );

    check(
        !rejected.valid &&
        rejected.leftCount == 0 &&
        rejected.rightCount == 0,
        "Invalid projection clears previous geometry"
    );

    // --------------------------------------------------------
    // Results
    // --------------------------------------------------------

    std::cout
        << "\n===== PROJECTION STATISTICS =====\n";

    std::cout
        << "Resolution: "
        << camera.width << "x"
        << camera.height << '\n';

    std::cout
        << "Straight left segments: "
        << straight.leftCount << '\n';

    std::cout
        << "Straight right segments: "
        << straight.rightCount << '\n';

    std::cout
        << "Straight near width: "
        << (rightNear.u - leftNear.u) *
           camera.width
        << " pixels\n";

    std::cout
        << "Straight far width: "
        << (rightFar.u - leftFar.u) *
           camera.width
        << " pixels\n";

    std::cout
        << "Left turn centre: "
        << leftTurnCentre << '\n';

    std::cout
        << "Right turn centre: "
        << rightTurnCentre << '\n';

    std::cout
        << "\nCAMERA TRAJECTORY PROJECTION "
        << "VALIDATION PASSED\n";

    return EXIT_SUCCESS;
}