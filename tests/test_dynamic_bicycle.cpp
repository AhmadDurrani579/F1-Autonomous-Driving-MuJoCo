#include "../src/models/DynamicBicycleModel.h"

#include <cassert>
#include <cmath>
#include <iostream>

int main() {
    DynamicBicycleParameters p;
    p.mass = 746.0;
    p.yawInertia = 2083.158;
    p.frontAxleDistance = 1.804826;
    p.rearAxleDistance = 1.795174;

    // Preliminary MuJoCo-fitted parameters; validation pending.
    p.frontCorneringStiffness = 389772.37;
    p.rearCorneringStiffness = 265073.09;

    DynamicBicycleModel model(p);

    // Test 1: Straight-line motion.
    DynamicBicycleState straight;
    straight.vx = 10.0;

    DynamicBicycleControl zeroControl;

    auto result = model.predict(
        straight, zeroControl, 0.01
    );

    assert(std::abs(result.x - 0.1) < 1e-6);
    assert(std::abs(result.y) < 1e-8);
    assert(std::abs(result.vy) < 1e-8);
    assert(std::abs(result.yawRate) < 1e-8);

    std::cout << "PASS: Straight-line motion\n";

    // Test 2: Zero-input stability over one second.
    auto state = straight;

    for (int i = 0; i < 100; ++i) {
        state = model.predict(
            state, zeroControl, 0.01
        );
    }

    assert(std::abs(state.x - 10.0) < 1e-5);
    assert(std::abs(state.y) < 1e-8);
    assert(std::abs(state.vy) < 1e-8);
    assert(std::abs(state.yawRate) < 1e-8);

    std::cout << "PASS: Zero-input stability\n";

    // Test 3: Positive steering produces positive yaw.
    DynamicBicycleState turning;
    turning.vx = 10.0;

    DynamicBicycleControl turnControl;
    turnControl.steering = 0.05;

    auto turned = model.predict(
        turning, turnControl, 0.01
    );

    assert(std::isfinite(turned.yawRate));
    assert(turned.yawRate > 0.0);
    assert(std::isfinite(turned.vy));

    std::cout << "PASS: Positive steering response\n";

    std::cout
        << "\nAll dynamic bicycle unit tests passed.\n";

    return 0;
}
