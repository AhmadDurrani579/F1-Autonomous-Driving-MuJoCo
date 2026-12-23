#include "sensors/CameraReadbackPool.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <thread>

using Pool = f1::CameraReadbackPool;

static void require(bool condition, const char* message)
{
    if (!condition) {

        std::cerr << "FAIL: " << message << '\n';

        std::exit(EXIT_FAILURE);
    }
}

static void pass(const char* message)
{
    std::cout << "PASS: " << message << '\n';
}

static void complete(const Pool::Submission& request)
{
    Pool::onReadbackComplete(
        request.pixels,
        request.numBytes,
        request.userData
    );
}

int main()
{
    std::cout
        << "\n===== CAMERA READBACK POOL VALIDATION =====\n";

    constexpr int width = 1920;
    constexpr int height = 1080;

    constexpr std::size_t frameBytes =
        static_cast<std::size_t>(width) * height * 4;

    Pool pool(width, height);

    // ========================================================
    // Test 1: Initial buffer allocation
    // ========================================================

    require(
        pool.statistics().free == 3,
        "Expected three free buffers"
    );

    pass("Triple-buffer initialization");

    // ========================================================
    // Test 2: Reserve all buffers
    // ========================================================

    auto first = pool.acquire(0.1, 1);
    auto second = pool.acquire(0.2, 2);
    auto third = pool.acquire(0.3, 3);

    require(
        first && second && third,
        "Buffer reservation failed"
    );

    require(
        first->numBytes == frameBytes &&
        second->numBytes == frameBytes &&
        third->numBytes == frameBytes,
        "Incorrect RGBA buffer size"
    );

    require(
        first->pixels != second->pixels &&
        first->pixels != third->pixels &&
        second->pixels != third->pixels,
        "Buffers share the same memory"
    );

    pass("Independent Full HD RGBA buffers");

    // ========================================================
    // Test 3: Buffer exhaustion
    // ========================================================

    auto fourth = pool.acquire(0.4, 4);

    require(
        !fourth,
        "Pool should reject capture when full"
    );

    require(
        pool.statistics().dropped == 1,
        "Incorrect dropped capture counter"
    );

    pass("Buffer exhaustion drops capture without waiting");

    // ========================================================
    // Test 4: In-flight frames cannot be consumed
    // ========================================================

    require(
        !pool.consumeReady([](const auto&) {}),
        "Unfinished GPU buffer was exposed"
    );

    pass("In-flight buffer protection");

    // ========================================================
    // Test 5: Simulated GPU completion
    // ========================================================

    std::fill_n(
        first->pixels,
        first->numBytes,
        static_cast<std::uint8_t>(123)
    );

    complete(*first);

    require(
        pool.statistics().ready == 1,
        "Completed frame not marked ready"
    );

    bool consumed = pool.consumeReady(
        [&](const Pool::FrameView& frame) {

            require(
                frame.width == width &&
                frame.height == height,
                "Incorrect frame resolution"
            );

            require(
                frame.sequence == 1 &&
                std::abs(frame.timestamp - 0.1) < 1e-9,
                "Incorrect capture metadata"
            );

            require(
                frame.rgba.size() == frameBytes,
                "Incorrect frame byte count"
            );

            require(
                frame.rgba.front() == 123 &&
                frame.rgba.back() == 123,
                "Image data corrupted"
            );

            require(
                pool.statistics().processing == 1,
                "Frame not marked processing"
            );
        }
    );

    require(consumed, "Ready frame not consumed");

    pass("Completion callback and pixel integrity");

    // ========================================================
    // Test 6: Buffer memory reuse
    // ========================================================

    auto reused = pool.acquire(0.5, 5);

    require(
        reused.has_value(),
        "Completed buffer not reusable"
    );

    require(
        reused->pixels == first->pixels,
        "Buffer memory was not reused"
    );

    pass("Preallocated memory reuse");

    // ========================================================
    // Test 7: Out-of-order completion
    // ========================================================

    complete(*third);
    complete(*second);

    require(
        pool.consumeReady(
            [](const Pool::FrameView& frame) {

                require(
                    frame.sequence == 2,
                    "Oldest ready frame not selected"
                );
            }
        ),
        "Second frame unavailable"
    );

    require(
        pool.consumeReady(
            [](const Pool::FrameView& frame) {

                require(
                    frame.sequence == 3,
                    "Unexpected frame sequence"
                );
            }
        ),
        "Third frame unavailable"
    );

    pass("Out-of-order completion handling");

    // ========================================================
    // Test 8: Simulation reset
    // ========================================================

    pool.reset();

    require(
        pool.statistics().inFlight == 1,
        "Reset released an outstanding transfer"
    );

    complete(*reused);

    require(
        !pool.consumeReady([](const auto&) {}),
        "Pre-reset frame was exposed"
    );

    require(
        pool.statistics().free == 3,
        "Reset did not recover all buffers"
    );

    pass("Reset safely discards outstanding frames");

    // ========================================================
    // Test 9: Unsubmitted request cancellation
    // ========================================================

    auto cancelled = pool.acquire(1.0, 6);

    require(
        cancelled.has_value(),
        "Cancellation reservation failed"
    );

    require(
        pool.cancel(*cancelled),
        "Request cancellation failed"
    );

    require(
        !pool.cancel(*cancelled),
        "Duplicate cancellation accepted"
    );

    pass("Unsubmitted request cancellation");

    // ========================================================
    // Test 10: Invalid callback size
    // ========================================================

    auto invalid = pool.acquire(1.1, 7);

    require(
        invalid.has_value(),
        "Invalid callback test reservation failed"
    );

    Pool::onReadbackComplete(
        invalid->pixels,
        invalid->numBytes - 1,
        invalid->userData
    );

    require(
        pool.statistics().ready == 0,
        "Invalid buffer accepted"
    );

    pass("Malformed completion rejected");

    // ========================================================
    // Test 11: Callback from another thread
    // ========================================================

    auto threaded = pool.acquire(1.2, 8);

    require(
        threaded.has_value(),
        "Threaded callback reservation failed"
    );

    std::thread worker([&] {

        complete(*threaded);
    });

    worker.join();

    require(
        pool.consumeReady(
            [](const Pool::FrameView& frame) {

                require(
                    frame.sequence == 8,
                    "Threaded completion metadata incorrect"
                );
            }
        ),
        "Threaded completion unavailable"
    );

    pass("Cross-thread callback handling");

    // ========================================================
    // Test 12: Consumer failure recovery
    // ========================================================

    auto exception = pool.acquire(1.3, 9);

    require(
        exception.has_value(),
        "Consumer exception reservation failed"
    );

    complete(*exception);

    bool caught = false;

    try {

        pool.consumeReady([](const auto&) {

            throw std::runtime_error(
                "Simulated perception failure"
            );
        });

    } catch (const std::runtime_error&) {

        caught = true;
    }

    require(caught, "Consumer exception not propagated");

    require(
        pool.statistics().free == 3,
        "Consumer failure leaked a buffer"
    );

    pass("Consumer exception recovery");

    // ========================================================
    // Test 13: Storage lifetime
    // ========================================================

    std::optional<Pool::Submission> outstanding;

    {
        Pool temporary(16, 16);

        outstanding = temporary.acquire(2.0, 10);

        require(
            outstanding.has_value(),
            "Lifetime test reservation failed"
        );
    }

    // Pool object has been destroyed, but callback
    // retains ownership of the outstanding storage.

    outstanding->pixels[0] = 255;

    complete(*outstanding);

    pass("Outstanding buffer survives pool destruction");

    // ========================================================
    // Test 14: Invalid metadata
    // ========================================================

    require(
        !pool.acquire(
            std::numeric_limits<double>::quiet_NaN(),
            11
        ),
        "Invalid timestamp accepted"
    );

    require(
        !pool.acquire(2.1, 0),
        "Invalid sequence accepted"
    );

    pass("Invalid capture metadata rejected");

    // ========================================================
    // Final statistics
    // ========================================================

    const auto stats = pool.statistics();

    std::cout
        << "\n===== FINAL STATISTICS =====\n"
        << "Resolution: "
        << width << "x" << height << '\n'
        << "Bytes per buffer: " << frameBytes << '\n'
        << "Total buffer bytes: " << frameBytes * 3 << '\n'
        << "Free buffers: " << stats.free << '\n'
        << "In-flight buffers: " << stats.inFlight << '\n'
        << "Ready buffers: " << stats.ready << '\n'
        << "Processing buffers: " << stats.processing << '\n'
        << "Completed frames: " << stats.completed << '\n'
        << "Dropped captures: " << stats.dropped << '\n'
        << "Rejected operations: " << stats.rejected << '\n';

    require(
        stats.free == 3 &&
        stats.inFlight == 0 &&
        stats.ready == 0 &&
        stats.processing == 0,
        "Buffer pool did not return to idle state"
    );

    std::cout
        << "\nCAMERA READBACK POOL VALIDATION PASSED\n";

    return EXIT_SUCCESS;
}