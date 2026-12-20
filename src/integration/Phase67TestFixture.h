#pragma once
#include <mujoco/mujoco.h>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>

namespace f1 {
// Test environment only. No ground-truth obstacle data enters the planner.
inline void updatePhase67TestFixture(const mjModel* m, mjData* d) noexcept {
    const char* enabled = std::getenv("F1_PHASE67_TEST_MOTION");
    if (!enabled || std::strcmp(enabled, "1") != 0 || !m || !d) return;
    const int body = mj_name2id(m, mjOBJ_BODY, "phase67_crossing_fixture");
    if (body < 0) return;
    const int mocap = m->body_mocapid[body];
    if (mocap < 0) return;
    const mjtNum* initial = m->body_pos + 3 * body;
    // Local +Y axis from the authored body orientation.
    mjtNum direction[3]{0,1,0}, world[3]{};
    mju_rotVecQuat(world, direction, m->body_quat + 4 * body);
    // Smooth lateral crossing, ±4 m, period 16 s, peak 1.57 m/s.
    const double displacement = 4.0 * std::sin(d->time * 0.39269908169872414 - 1.5707963267948966);
    for (int i=0;i<3;++i)
        d->mocap_pos[3*mocap+i] = initial[i] + displacement*world[i];
}
}
