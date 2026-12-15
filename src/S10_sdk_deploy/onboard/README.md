# S10 机载构建与验证

对应[云深处开源悬赏 2](https://developer.deeprobotics.cn/community/t/2-10-000-s10-sdk/337)，基于 [DeepRoboticsLab/sdk_deploy 的 aebe93a](https://github.com/DeepRoboticsLab/sdk_deploy/tree/aebe93a7db39ecfec01af40ba269b8456b733d94)。代码和测试由 Codex 辅助完成。测量环境、结果及待确认项目见[本地报告](RESULTS.md)。需要官方在 S10 上独立验收。

## 两种构建路径

- 开发环境沿用仓库原有的 `colcon` 工作流与 rclcpp，保留标准 ROSIDL 语言绑定。需要用 Python 接入的仿真开发、通用 ROS 2 工作区和其他机型请继续使用该入口。
- 单独的机载构建面向 Linux AArch64、ROS 2 Jazzy、GNU Make 与 GCC。它从空目录构建 S10 应用、手柄库和全部 20 个消息、1 个服务的 C 绑定，含类型描述、分发、Fast RTPS 与 introspection。程序直接使用 ROS 2 rcl。此入口不构建本机程序没有链接的 drdds C++、Python 和 Rust 绑定。接收端仍可使用另一工作区原版生成的 Python 绑定。

这两种路径的构建入口、ROS 客户端层和产物集合有差别。请评审时先确认机载交付范围是否满足“保留 SDK 的必要功能”。不应把本机的比例当作实机结果。

## 在 RK3588 上复测

使用原生 ARM64，准备两个独立目录。将官方代码检出到 `../sdk-original`，提交为上面的完整 SHA。当前目录使用候选代码。先确认使用同一份 Jazzy 安装和系统工具链。不要同时加载两个工作区的环境。

```bash
source /opt/ros/jazzy/setup.bash
uname -m
aarch64-linux-gnu-g++ --version
cmake --version
make --version
python3 src/S10_sdk_deploy/onboard/checks/benchmark.py \
    ../sdk-original ../results-s10 --pairs 3 --jobs 4
```

`../results-s10` 应为未使用过的路径。可按机器条件更改 `--jobs`，原版和机载版始终使用同一个值。临时空间要能容纳两套构建输出及源文件。计时使用单调时钟，覆盖整个命令直至安装完成。源文件准备和额外数值校验在计时区间之外。

1. 每轮复制两个相关包到全新的临时路径，保留仓库随附的 ONNX Runtime 和模型。两边均无 build、install 和 log 目录，不使用 ccache、PCH 或上次生成的接口文件，也不做系统页缓存清除。奇偶轮交换构建顺序。
2. 原版通过 `colcon build --packages-up-to s10_sdk_deploy --cmake-args -DBUILD_PLATFORM=arm` 构建。机载版通过 `make -j4 -f src/S10_sdk_deploy/onboard/Makefile` 构建。上层 Make 与 CMake 生成的 Makefile 共用 jobserver。应用均为 Release、GNU++17、-O3、-DNDEBUG、-fPIC。ROSIDL 的各个 C 类型支持库分别与原版核对标志。
3. 保留构建目录，在临时副本内把每条腿的第一组默认值从 80 与 2 改成 81 与 2.1，然后恢复。该变动仅用于离线辨识，实机验收应由厂商选择参数。每次比较目标文件的修改时间和安装程序的 SHA-256。输出 `measurements.json`、逐次日志和参数差异。
4. 最后一轮比较原版与候选版的实际模型输出。在 192 帧内逐项校验 16 个轴的位置、速度、kp、kd 和前馈量，覆盖启动渐变到稳态的切换。候选测试链接实际构建出的 policy.o 和 gains.o。另对生成的 C 接口源码、类型描述和相关类型支持逐文件比对。
5. 仅在网络接口只有 lo 的环境中，测试脚本才额外运行回环测试。用原版 rclpy 绑定与候选 rcl 代码交换五路模拟输入和一条响应，包含空列表、动态数组、中文文本、退订和 SIGINT。测试使用 `/s10_qa/` 下的独立话题。普通联网机器会明确跳过它。整个基准不启动机器人控制进程。

## 单独构建与检查

在一份没有旧构建结果的候选工作区里，执行以下命令只会编译、安装并查询索引。

```bash
source /opt/ros/jazzy/setup.bash
make -j4 -f src/S10_sdk_deploy/onboard/Makefile
source install/s10_onboard/setup.bash
ros2 pkg prefix drdds
ros2 pkg executables s10_sdk_deploy
ros2 interface list | grep 'drdds/'
```

输出位于 `build/s10_onboard/` 和 `install/s10_onboard/`。程序沿用仓库里的模型和运行库路径，构建后保留源目录。若仅修改 `src/S10_sdk_deploy/run_policy/s10_gains.cpp`，重复运行同一个 make 命令即可。验收时用日志检查只重新编译该文件、链接和安装。若更换平台、ROS 发行版或工具链，请使用新工作区。

## 为什么能减少等待

- 原有策略入口把默认增益写在包含 Eigen 和 ONNX 的头文件中。当前实现把常量留在一个仅包含普通浮点数组的翻译单元中。模型初始化仍按原顺序为四条腿复制增益。
- 状态机、手柄输入、推理与 ROS 通信分开编译。普通输入协议类型不再依赖矩阵库。机载版允许独立的 C++ 文件与 ROSIDL 配置、生成并行，ROS 头文件就绪后即可编译接收端。
- 按库合并适合一起编译的源文件。会重复定义私有标识符的描述文件仍分开编译。保留完整的消息源、服务源和类型散列，构建时由本机 ROSIDL 生成。
- 安装主程序时先比较内容，再通过同一目录内的替换发布新二进制。连续两次同秒改参并恢复时，不依赖文件时间戳判断程序是否变化。

本地测试没有覆盖机器人电源、执行器、实体输入设备、长时间实时性和板载负载。涉及实机评估时，请由云深处团队按自身测试规程验证实际消息频率、启动和停止、信号退出、输入设备、接口兼容性以及控制循环时序。
