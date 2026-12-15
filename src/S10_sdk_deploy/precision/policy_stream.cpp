// SPDX-License-Identifier: BSD-3-Clause
// Offline test of S10PolicyRunner itself. Binary stdin/stdout only, no ROS node.
#include "s10_policy_runner.hpp"
#include <cstdio>
#include <array>

int main(int argc, char** argv) {
    if (argc != 2) return 2;
    S10PolicyRunner runner("s10_policy", argv[1]);
    runner.OnEnter();
    std::array<float, 43> sample{};
    while (true) {
        const auto n = std::fread(sample.data(), sizeof(float), sample.size(), stdin);
        if (n == 0 && std::feof(stdin)) return 0;
        if (n != sample.size()) return 3;
        if (sample[0] > .5f) runner.OnEnter();
        UserCommand user{};
        user.safe_control_mode = static_cast<uint8_t>(sample[1]);
        user.forward_vel_scale = sample[2];
        user.side_vel_scale = sample[3];
        user.turnning_vel_scale = sample[4];
        RobotBasicState state(16);
        for (int i=0; i<3; ++i) {
            state.base_rpy(i) = sample[5+i];
            state.base_omega(i) = sample[8+i];
        }
        state.base_rot_mat=RpyToRm(state.base_rpy);
        for (int i=0; i<16; ++i) {
            state.joint_pos(i) = sample[11+i];
            state.joint_vel(i) = sample[27+i];
        }
        auto out = runner.getRobotAction(state, user);
        auto matrix = out.ConvertToMat();
        for (int j=0; j<5; ++j)
            if (std::fwrite(matrix.col(j).data(),sizeof(float),16,stdout)!=16) return 4;
        std::fflush(stdout);
    }
}
