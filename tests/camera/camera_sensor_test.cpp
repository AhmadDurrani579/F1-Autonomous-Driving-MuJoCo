#include "sensors/CameraSensor.h"

#include <cassert>
#include <cmath>
#include <iostream>
#include <memory>
#include <vector>

int main()
{
    std::cout
        << "\n===== CAMERA SENSOR VALIDATION =====\n";

    // ========================================================
    // 1. Load camera configuration
    // ========================================================

    CameraConfig config;

    std::string error;

    if (!config.loadFromYaml(
            "config/camera.yaml",
            error)) {

        std::cerr << error << '\n';

        return 1;
    }

    assert(config.width == 1920);

    assert(config.height == 1080);

    assert(config.frequencyHz == 30.0);

    assert(config.pixelCount() == 2073600);

    assert(config.frameSizeBytes() == 6220800);

    std::cout
        << "PASS: Camera configuration\n";

    // ========================================================
    // 2. Load MuJoCo model
    // ========================================================

    char modelError[1024] = {};

    std::unique_ptr<
        mjModel,
        decltype(&mj_deleteModel)
    > model(
        mj_loadXML(
            "models/formula1_monza_lidar_optimised.xml",
            nullptr,
            modelError,
            sizeof(modelError)
        ),
        &mj_deleteModel
    );

    if (!model) {

        std::cerr << modelError << '\n';

        return 1;
    }

    std::cout
        << "PASS: Monza model loaded\n";

    // ========================================================
    // 3. Initialize camera
    // ========================================================

    CameraSensor camera;

    if (!camera.initialize(
            model.get(),
            config,
            error)) {

        std::cerr << error << '\n';

        return 1;
    }

    assert(camera.isInitialized());

    assert(camera.cameraId() >= 0);

    std::cout
        << "PASS: Camera initialized\n"
        << "Camera ID: "
        << camera.cameraId() << '\n';

    // ========================================================
    // 4. Reject unknown camera
    // ========================================================

    CameraConfig invalidConfig = config;

    invalidConfig.name = "missing_camera";

    CameraSensor invalidCamera;

    assert(!invalidCamera.initialize(
        model.get(),
        invalidConfig,
        error
    ));

    std::cout
        << "PASS: Missing camera rejected\n";

    // ========================================================
    // 5. Verify FOV consistency
    // ========================================================

    invalidConfig = config;

    invalidConfig.verticalFovDeg = 60.0;

    assert(!invalidCamera.initialize(
        model.get(),
        invalidConfig,
        error
    ));

    std::cout
        << "PASS: FOV mismatch rejected\n";

    // ========================================================
    // 6. Validate 30 Hz capture scheduling
    // ========================================================

    camera.reset();

    std::size_t captureCount = 0;

    double previousTimestamp = -1.0;

    for (int step = 0; step < 500; ++step) {

        const double simulationTime =
            static_cast<double>(step) * 0.002;

        auto request =
            camera.beginCapture(simulationTime);

        if (!request) {
            continue;
        }

        assert(
            request->timestamp >
            previousTimestamp
        );

        previousTimestamp =
            request->timestamp;

        ++captureCount;

        // Verify that a second simultaneous request
        // is not permitted.

        assert(!camera.beginCapture(
            simulationTime
        ));

        camera.cancelCapture(*request);
    }

    assert(captureCount == 30);

    std::cout
        << "PASS: Acquisition scheduling\n"
        << "Capture requests per second: "
        << captureCount << '\n';

    // ========================================================
    // 7. Validate completed RGB image
    // ========================================================

    camera.reset();

    auto request =
        camera.beginCapture(0.0);

    assert(request.has_value());

    std::vector<std::uint8_t> pixels(
        config.frameSizeBytes(),
        128
    );

    CameraFrame frame;

    assert(camera.completeCapture(

        *request,

        std::move(pixels),

        2.5,

        frame,

        error
    ));

    assert(frame.isValid());

    assert(frame.width == 1920);

    assert(frame.height == 1080);

    assert(frame.channels == 3);

    assert(frame.pixels.size() == 6220800);

    assert(frame.rowStride() == 5760);

    assert(frame.sequence == request->sequence);

    assert(frame.timestamp == request->timestamp);

    assert(camera.frameCount() == 1);

    std::cout
        << "PASS: Full HD RGB frame accepted\n"
        << "Frame bytes: "
        << frame.pixels.size() << '\n';

    // ========================================================
    // 8. Reject duplicate completion
    // ========================================================

    assert(!camera.completeCapture(
        *request,
        {},
        1.0,
        frame,
        error
    ));

    std::cout
        << "PASS: Duplicate completion rejected\n";

    // ========================================================
    // 9. Reject incorrect image size
    // ========================================================

    auto badRequest =
        camera.beginCapture(0.034);

    assert(badRequest.has_value());

    std::vector<std::uint8_t> invalidPixels(100);

    assert(!camera.completeCapture(

        *badRequest,

        std::move(invalidPixels),

        1.0,

        frame,

        error
    ));

    // Previously published frame remains unchanged.

    assert(frame.isValid());

    assert(camera.frameCount() == 1);

    std::cout
        << "PASS: Incorrect RGB buffer rejected\n";

    // ========================================================
    // 10. Reset and reject stale capture
    // ========================================================

    auto oldRequest =
        camera.beginCapture(0.068);

    assert(oldRequest.has_value());

    camera.reset();

    auto newRequest =
        camera.beginCapture(0.0);

    assert(newRequest.has_value());

    assert(
        oldRequest->generation !=
        newRequest->generation
    );

    assert(!camera.completeCapture(
        *oldRequest,
        {},
        1.0,
        frame,
        error
    ));

    // The stale completion must not cancel the new request.

    std::vector<std::uint8_t> newPixels(
        config.frameSizeBytes(),
        128
    );

    assert(camera.completeCapture(
        *newRequest,
        std::move(newPixels),
        2.0,
        frame,
        error
    ));

    assert(frame.isValid());

    assert(camera.frameCount() == 1);

    std::cout
        << "PASS: Stale capture rejected after reset\n";

    std::cout
        << "\nCAMERA SENSOR VALIDATION PASSED\n";

    return 0;
}