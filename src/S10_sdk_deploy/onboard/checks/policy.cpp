#include <array>
#include <cmath>
#include <cstdio>
#include <functional>
#include <memory>
#include <unordered_map>
#include <stdexcept>
#ifdef S10_LINK_CORE
#include "policy_runner_base.hpp"
#else
#include "s10_policy_runner.hpp"
#endif

// Pure offline inference. No robot interface, DDS or network initialization.
int main(int argc, char **argv) {
    if (argc != 3) return 2;
#ifdef S10_LINK_CORE
    auto policy = s10::make_policy(argv[1]);
#else
    auto policy = std::make_shared<S10PolicyRunner>("s10_policy", argv[1]);
#endif
    std::unique_ptr<FILE, decltype(&std::fclose)> out(std::fopen(argv[2], "wb"), &std::fclose);
    if (!out) return 3;
    types::RobotBasicState state;
    types::UserCommand cmd{};
    policy->OnEnter();
    for (int i = 0; i < 192; ++i) {
        const float t = float(i) * .01f;
        state.base_rpy << .04f * std::sin(t), .02f * std::cos(t), .01f * std::sin(2.f * t);
        state.base_rot_mat = RpyToRm(state.base_rpy);
        state.base_omega << t, -t, .001f;
        cmd.forward_vel_scale = .1f * std::sin(t);
        cmd.side_vel_scale = -.04f * std::cos(2.f * t);
        cmd.turnning_vel_scale = .02f;
        for (int axis = 0; axis < 16; ++axis) {
            state.joint_pos[axis] = .1f * std::cos(t + axis);
            state.joint_vel[axis] = .02f * std::sin(t + axis);
        }
        auto result = policy->getRobotAction(state, cmd).ConvertToMat();
        if (result.rows() != 16 || result.cols() != 5 || !result.allFinite()) return 4;
        if (std::fwrite(result.data(), sizeof(float), 80, out.get()) != 80) return 5;
    }
    return std::fflush(out.get()) == 0 ? 0 : 6;
}
