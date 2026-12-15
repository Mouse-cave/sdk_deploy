// SPDX-License-Identifier: BSD-3-Clause
// Test-only FFI. No ROS, DDS, network, hardware or real-time thread.
#include "s10_level_walk.hpp"
#include <algorithm>
using namespace s10_precision;

extern "C" {
LevelWalk* create_walk() { return new LevelWalk; }
void destroy_walk(LevelWalk* walk) { delete walk; }
void reset_walk(LevelWalk* walk) { walk->reset(); }

int simulate_tick(LevelWalk* walk, const double* cmd, const double* imu, const double* q,
                  const double* dq, double* target_q, double* target_dq) {
    State st{};
    Targets ref{};
    std::copy_n(imu, 3, st.rpy.begin());
    std::copy_n(imu+3, 3, st.gyro.begin());
    std::copy_n(q, 16, st.q.begin());
    std::copy_n(dq, 16, st.dq.begin());
    std::copy_n(target_q, 16, ref.position.begin());
    std::copy_n(target_dq, 16, ref.velocity.begin());
    if (!walk->tick(st, {cmd[0], cmd[1], cmd[2]}, ref)) return 0;
    std::copy_n(ref.position.begin(), 16, target_q);
    std::copy_n(ref.velocity.begin(), 16, target_dq);
    return 1;
}
}
