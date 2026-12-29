#include "sensors/CameraFramePairer.h"
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>

using Pairer = f1::CameraFramePairer;

static void require(bool value, const char* message) {
    if (!value) { std::cerr << "FAIL: " << message << '\n'; std::exit(1); }
    std::cout << "PASS: " << message << '\n';
}

static Pairer::Image rgb(std::uint8_t value = 1) {
    return {4, 2, std::vector<std::uint8_t>(4 * 2 * 3, value)};
}

static Pairer::Image segmentation(std::uint8_t value = 2) {
    return {2, 1, std::vector<std::uint8_t>(2 * 1 * 4, value)};
}

static bool registerOne(Pairer& p, std::uint64_t generation,
                        std::uint64_t sequence, double time) {
    return p.registerFrame(generation, sequence, time, {0, -1, 1}, {"car_a", "car_b"});
}

int main() {
    using Kind = Pairer::Kind;
    using Result = Pairer::Result;
    Pairer p(7, 2);
    require(registerOne(p, 7, 1, 1.0) && registerOne(p, 7, 2, 2.0) &&
            !registerOne(p, 7, 3, 3.0) && p.pendingCount() == 2,
            "Bounded pending pairs apply backpressure");
    require(p.accept(7, 2, 2.0, Kind::kSegmentationRgba, segmentation(22)).result == Result::kWaiting &&
            p.accept(7, 1, 1.0, Kind::kRgb, rgb(11)).result == Result::kWaiting,
            "Out-of-order components remain independent");
    require(p.accept(7, 1, 1.0, Kind::kRgb, rgb(99)).result == Result::kRejected,
            "Duplicate component rejected without replacing first");
    auto pair2 = p.accept(7, 2, 2.0, Kind::kRgb, rgb(12));
    auto pair1 = p.accept(7, 1, 1.0, Kind::kSegmentationRgba, segmentation(21));
    require(pair2.result == Result::kReady && pair1.result == Result::kReady &&
            pair2.pair->sequence == 2 && pair1.pair->sequence == 1 &&
            pair1.pair->rgb.pixels[0] == 11 && pair1.pair->segmentation.pixels[0] == 21 &&
            pair2.pair->rgb.pixels[0] == 12 && pair2.pair->segmentation.pixels[0] == 22 &&
            pair1.pair->geomToInstance == std::vector<int>({0, -1, 1}) &&
            pair1.pair->instanceNames[1] == "car_b" && p.pendingCount() == 0,
            "Correct RGB, segmentation and mapping emitted by sequence");
    require(p.accept(7, 1, 1.0, Kind::kRgb, rgb()).result == Result::kRejected,
            "Late duplicate cannot form a second pair");
    require(registerOne(p, 7, 3, 3.0) &&
            p.accept(7, 3, 3.0, Kind::kRgb, rgb()).result == Result::kWaiting &&
            p.cancel(7, 3) &&
            p.accept(7, 3, 3.0, Kind::kSegmentationRgba, segmentation()).result == Result::kRejected,
            "Cancelled partial pair rejects late completion");
    require(registerOne(p, 7, 4, 4.0) &&
            p.accept(7, 4, 4.001, Kind::kRgb, rgb()).result == Result::kRejected &&
            p.pendingCount() == 0,
            "Timestamp mismatch invalidates the pair");
    require(registerOne(p, 7, 5, 5.0) &&
            p.accept(7, 5, 5.0, Kind::kRgb, {4, 2, {1}}).result == Result::kRejected &&
            p.pendingCount() == 0,
            "Malformed image invalidates the pair");
    require(registerOne(p, 7, 6, 6.0) &&
            p.accept(7, 6, 6.0, Kind::kRgb, rgb()).result == Result::kWaiting &&
            p.accept(7, 6, 6.0, Kind::kSegmentationRgba,
                     {1, 1, std::vector<std::uint8_t>(4, 1)}).result == Result::kRejected &&
            p.pendingCount() == 0,
            "Mismatched view aspect ratio rejected");
    require(registerOne(p, 7, 7, 7.0), "Pending frame registered before reset");
    p.reset(8);
    require(registerOne(p, 8, 1, 0.0) &&
            p.accept(7, 1, 1.0, Kind::kRgb, rgb()).result == Result::kRejected &&
            p.accept(8, 1, 0.0, Kind::kRgb, rgb()).result == Result::kWaiting &&
            p.accept(8, 1, 0.0, Kind::kSegmentationRgba, segmentation()).result == Result::kReady,
            "Reset generation prevents stale callback cross-pairing");
    require(!p.registerFrame(8, 2, 1.0, {0}, {"car_a", "car_b"}) &&
            !p.registerFrame(8, 2, 1.0, {0, 1}, {"same", "same"}) &&
            !registerOne(p, 8, 2, std::numeric_limits<double>::quiet_NaN()),
            "Invalid mapping and metadata rejected");
    std::cout << "\nCAMERA FRAME PAIRER TEST PASSED\n";
}
