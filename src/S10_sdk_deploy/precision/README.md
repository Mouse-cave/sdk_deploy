# S10 平地低速指令实验 R2

针对[开源悬赏 1](https://developer.deeprobotics.cn/community/t/336)的**仿真候选**。由 Mouse Cave Automation 借助 OpenAI Codex 开发，基于 [DeepRoboticsLab/sdk_deploy @ aebe93a7](https://github.com/DeepRoboticsLab/sdk_deploy/tree/aebe93a7db39ecfec01af40ba269b8456b733d94)，沿用仓库 BSD-3-Clause 许可。无新训练、权重或数据集，保留原有 ONNX 及其推理历史。

[结果与未通过的工况](RESULTS.md) · [35.4 秒双栏回放](evidence/S10-SI.mp4) · [原始汇总](evidence/flat.json) · [控制头文件](s10_level_walk.hpp)

本目录仅用于离线评估。未连接控制器、启动 ROS 节点或验证实机。先看横移起步与落脚、零速残移、转向脉动和载荷变化。真实地面、轮胎偏差、关节温升及越障需由厂商进一步判断。

## 与[首版](https://github.com/Mouse-cave/sdk_deploy/tree/ea234515cf15db258ffe1d3a936ea6b8877a31cf/src/S10_sdk_deploy/precision)的差别

- R2 调整支撑宽度、载荷分配与轮速。六向分别连续运行 60 秒，取从起步开始的 10、16、24、30、60 秒前缀，逐台核对 16 台电机。480 项扭矩 RMS 比值中最大为 0.993115。窗口重叠，不能视作独立样本。横移十秒位移从 46.57 cm 降至 45.60 cm，峰值扭矩从 11.33 升至 12.50 N·m。
- 同一次控制会话中，停稳后再次横移或转向会按当时的关节角重新建立落脚参考。补测所有单轴排列和三档间隔。
- 新增横向门槛对照。在 108 个固定工况里没有四轮全部越过门槛的案例。横移转向时的载荷扰动、退出时的偏航和短时峰值仍值得复核，详见 [RESULTS.md](RESULTS.md)。

无需编译就能核对主要数据，使用 Python 3.10 以上版本在本目录执行 `python3 review.py`。脚本复算发布的 JSON 表，不重新执行仿真。

## 接入位置

`run_policy/s10_policy_runner.hpp` 仍然每轮执行官方网络。前 150 次调用保持原输出。实验开启后，稳定站姿且小幅输入才允许切入，修改返回副本中的目标位置与速度。原有反馈增益、前馈力矩、网络缓存、状态机和 DDS 消息格式不变。通过 CMake 变量 `S10_LEVEL_WALK` 选择模式。

| 设置 | 低速模块取值 | 分别施加目标 0.05 时的外部单轴输入 |
| --- | --- | --- |
| `OFF` 默认 | 上游逻辑 | 用各自对照组的输入 |
| `SI` | 外部 UserCommand 的三个原始数值 | 0.05、0.05、0.05 |
| `POLICY` | 上游乘 1.5、0.5、0.6 后的三个分量 | 0.05/1.5、0.05/0.5、0.05/0.6 |

同组原版和改版接收相同的外部指令。把两种口径分开，便于团队按实际下发点复核。数据表中速度的单位分别为 m/s、m/s、rad/s。

- 纯前进采用四轮滚动。横移、转向用对角轮组交替抬落，周期 1.24 秒。支撑期积分轮地接触点的目标侧向位移，摆动起点确定下一次落位，缓和突变指令。
- 根据关节角和标称轮缘几何做逆解，用模型质量和支撑分配估算静态力矩补偿。IMU 提供姿态、角速度及航向误差。仿真世界坐标、机体真值速度、接触力和未来指令都不作为控制输入。
- 首次进入要求横滚和俯仰的绝对值均不大于 0.055 rad，另有限制关节角及角速度的检查。速度范围见 `LevelWalk::small`。指令归零会完成已经发起的摆动，保留当前站姿。超出低速范围用 45 个策略周期过渡回原输出。上游控制模式标记非零时重置实验状态。该设计未经设备安全认证。
- 在迈步过程中，`RimGaps` 根据关节角和机身姿态估计四个轮缘的相对高度，比较最低两点以及预计承重的对角轮。高差或横滚趋势异常时，尝试在 12 或 26 个周期内过渡给原策略，之后要求连续收到 20 个中性输入才允许重新进入。它不读取接触力。这些条件在平地模型上调过，改变载荷可能导致误退出。

## 快速复核

以下命令都从本分支仓库根目录执行。使用独立 Python 环境，示例采用 Python 3.12、C++17 编译器及 POSIX shell。请保持 Python 断言开启。下列测试不会联网或启动设备，安装依赖需另行获取软件包。

```bash
python3 -m venv /tmp/s10-review-venv
. /tmp/s10-review-venv/bin/activate
python -m pip install numpy==1.26.4 mujoco==3.4.0 onnxruntime==1.23.2
SDK="$PWD/src/S10_sdk_deploy"
P="$SDK/precision"
OUT=$(mktemp -d)
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python "$P/verify.py" --suite flat --output "$OUT/bridge"
for test in stress_si stress transverse sampled; do
  python "$P/verify.py" --suite "$test" --output "$OUT/bridge" || exit 1
done
```

此路径由 Python 执行官方模型，用 `bridge.cpp` 调用同一 C++ 控制头文件。与原厂 C++ runner 的 float 精度、算子实现和状态组装可能略有不同。额外可跑 `--suite ramp`。设置了 `S10_ROOT` 时脚本会从该绝对路径取资源，默认从本目录的上一级读取。脚本校验平地 XML 和权重的 SHA-256。

## 原生对照

以下命令接上节环境。须能读取上游基准提交且使用 Linux AArch64 或 x86_64。四个管道程序从同一份权重加载，链接 SDK 随附的 ONNX Runtime。原版头文件通过 `git archive` 单独提取。若没有提供 `ORIGINAL_S10_ROOT`，脚本只能对比改版的 OFF 路径，不能验证它与上游相同。请每次用空目录输出二进制和结果。

```bash
REF=aebe93a7db39ecfec01af40ba269b8456b733d94
mkdir "$OUT/stock"
git archive "$REF" src/S10_sdk_deploy/run_policy src/S10_sdk_deploy/include \
  | tar -x -C "$OUT/stock"
ORIGINAL_S10_ROOT="$OUT/stock/src/S10_sdk_deploy" \
  bash "$P/compile_runner.sh" "$OUT/bin"
for test in passthrough flat sequences signed ramp curb transverse sampled; do
  python "$P/verify.py" --suite "$test" --native-dir "$OUT/bin" \
    --output "$OUT/native" --record || exit 1
done
```

复查首版的两处问题时，使用相同的原厂 ONNX、接口和物理模型。再从首版提交取出策略头文件，复测正横移 60 秒与负横移遇到 8 mm 门槛的轨迹。

```bash
FIRST=ea234515cf15db258ffe1d3a936ea6b8877a31cf
mkdir "$OUT/r1"
git archive "$FIRST" src/S10_sdk_deploy/run_policy \
  src/S10_sdk_deploy/precision/s10_level_walk.hpp | tar -x -C "$OUT/r1"
OLD="$OUT/r1/src/S10_sdk_deploy"
case "$(uname -m)" in
  aarch64) arch=arm ;;
  x86_64) arch=x86 ;;
  *) exit 1 ;;
esac
ORT="$SDK/third_party/onnxruntime/$arch"
c++ -std=c++17 -O2 -Wno-deprecated-declarations -DS10_LEVEL_WALK=1 \
  -I"$OLD/run_policy" -I"$SDK/include/types" -I"$SDK/include/utils" \
  -I"$SDK/third_party/eigen" -I"$ORT/include" "$P/policy_stream.cpp" \
  -L"$ORT/lib" -Wl,-rpath,"$ORT/lib" -lonnxruntime -pthread -ldl -o "$OUT/r1/stream-R1"
python "$P/prior.py" "$OUT/bin" "$OUT/r1/stream-R1" \
  "$OLD/precision/s10_level_walk.hpp" "$OUT/native"
cp -R "$OUT/bridge" "$OUT/native/bridge"
python "$P/review.py" "$OUT/native"
```

原生回放每步输入 43 个 float，包括重新进入标志、模式、外部指令、姿态、角速度、关节位置和速度。管道读回 `RobotAction::ConvertToMat` 五列共 80 个 float。力矩前馈非零或输出非有限值会让测试失败。平地的 `--record` 才会额外保存重渲染所需的 NPZ。若在容器内运行原生程序，请确保其能读到本次命令传入的模型路径。

本次实际验证覆盖 Linux ARM64 的四个原生回放程序，未重新构建整个 ROS 工作区。在已配置 ROS 2 Jazzy 和 colcon 的 Linux ARM64 上，以下仅编译 SDK。用 `OFF` 或 `POLICY` 替换 `SI` 可复核另两种配置。

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to s10_sdk_deploy \
  --cmake-args -DBUILD_PLATFORM=arm -DS10_LEVEL_WALK=SI
```

## 可选重渲染

需要有可用的 MuJoCo OpenGL 后端、Pillow 和带 libx264 的 FFmpeg。将字体路径改为本机可读的中文和拉丁字体。输出为 `$OUT/native/S10-SI.mp4`。省略 `--video` 可抽检九幅静帧。回放直接使用原生测试得到的 qpos，在固定机位重绘。接地条每格取 40 毫秒内的轮地平均法向力，以 10 N 为显示阈值。

```bash
python -m pip install Pillow
export CJK_FONT=/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc
export LATIN_FONT=/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf
python "$P/replay.py" "$OUT/native" --video
```

`evidence/` 只保存对照结果、环境和回放。根目录是原生结果，`bridge/` 包含额外干扰试验和可观察控制状态的横向门槛复测。运行记录中的控制与轨迹摘要按小端 float64 连续字节计算，用于同一环境逐点比对。跨编译器、CPU 和运行时请比较指标及轨迹，不要求哈希相同。
