# S10 低速运动仿真 R3

[开源悬赏 1](https://developer.deeprobotics.cn/community/t/336)的离线候选。Mouse Cave Automation 使用 OpenAI Codex 编写代码、制作回放并复核。上游 [DeepRoboticsLab/sdk_deploy @ aebe93a7](https://github.com/DeepRoboticsLab/sdk_deploy/tree/aebe93a7db39ecfec01af40ba269b8456b733d94)，遵循原仓库 BSD-3-Clause。沿用官方策略，无再训练或新增权重。默认关闭。未启动 ROS 节点、向实机发送指令或测量关节温度。

[数据和局限](RESULTS.md) · [R2 与 R3，含失败的四段回放](evidence/S10-R3.mp4) · [原版与 R3，单轴各 10 秒](evidence/S10-SI.mp4) · [控制器](s10_level_walk.hpp)

## 本次解决了什么

[前一版 R2](https://github.com/Mouse-cave/sdk_deploy/tree/811393aca7c5e7c3ddf7326e6c009df26f257581/src/S10_sdk_deploy/precision)在横移有偏载时有过早退出，在小台阶前也可能停住。R3 改了三处。

1. 横移起步时，取上一次静止的原策略关节位置目标，用原有 PD 参数估计四个外展关节的负载偏差。对落脚和支撑分配施加限幅修正，最大 8.7 mm。只在横向指令占主导时放宽两个轮缘高差判据，原姿态与角速度边界保持不变。该校正由仿真模型拟合，不能据此估算真实载荷。
2. 前后滚动时，用轮速和腿部运动估计持续滚动不足。额外速度补偿有上限、计时和衰减。遇到持续阻挡时逐渐收回。没有使用地形标签或力传感器。
3. 停轮时对滚动误差做带泄漏的限幅积分。保留原厂网络计算、增益、前馈通道和切换机制。复测了连续指令、原厂坡道、抬轮、力矩和异常接触。

在这批固定模拟条件下，96 组偏载横移中达到本地跟踪标准的组数从 75 升至 95。5、8、12 mm 前后向门槛各 20 次均越过，30 mm 仍为 0/20。零件偏差、传感器误差、实际步态、越障和热表现都需要厂商继续验证。**扩展工况中存在电机扭矩 RMS 高于原版、强偏航和未通过的案例。**

仅看结果时，在本目录执行 `python3 review.py`，Python 3.10 及以上无需额外依赖。它交叉检查公开的 JSON、JSONL 记录和头文件指纹，不执行仿真。用 `python3 -m unittest -v test_audit_load` 复核阈值、非有限值、重复键和缺失电机等处理。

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

## 复现实验

从本分支仓库根目录执行，使用新输出目录，保持 Python 断言开启。采用 Python 3.12、C++17，示例 Shell 为 Bash。管道程序需要 Linux AArch64 或 x86_64，使用 SDK 随附的 ONNX Runtime。下载依赖后可离线运行。无需连接设备。复核历史版需要能用 `git archive` 读取下列三个提交，建议完整克隆本分支。

```bash
set -euo pipefail
OUT=$(mktemp -d)
python3 -m venv "$OUT/venv"
source "$OUT/venv/bin/activate"
python -m pip install numpy==1.26.4 mujoco==3.4.0 onnxruntime==1.23.2
REL=src/S10_sdk_deploy
SDK="$PWD/$REL"
P="$SDK/precision"
export S10_ROOT="$SDK" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
REF=aebe93a7db39ecfec01af40ba269b8456b733d94
FIRST=ea234515cf15db258ffe1d3a936ea6b8877a31cf
PREV=811393aca7c5e7c3ddf7326e6c009df26f257581
mkdir -p "$OUT"/{stock,r1,r2,native/bridge}
git archive "$REF" "$REL/run_policy" "$REL/include" | tar -x -C "$OUT/stock"
git archive "$FIRST" "$REL/run_policy" "$REL/precision/s10_level_walk.hpp" | tar -x -C "$OUT/r1"
git archive "$PREV" "$REL/run_policy" "$REL/precision/s10_level_walk.hpp" | tar -x -C "$OUT/r2"
ORIGINAL_S10_ROOT="$OUT/stock/$REL" bash "$P/compile_runner.sh" "$OUT/bin"
bash "$P/compile_history.sh" "$OUT/r1/$REL" "$OUT/r2/$REL" "$OUT/bin"
D="$OUT/native"
for name in passthrough flat sequences signed ramp curb transverse sampled; do
  python "$P/verify.py" --native-dir "$OUT/bin" --suite "$name" --output "$D" --record
done
python "$P/prior.py" "$OUT/bin" "$OUT/bin/stream-R1" \
  "$OUT/r1/$REL/precision/s10_level_walk.hpp" "$D"
for test in lateral rolling; do
  python "$P/load_sweep.py" --native-dir "$OUT/bin" "$test" "$D/$test.jsonl"
done
python "$P/traction.py" --native-dir "$OUT/bin" "$D/traction.jsonl"
```

每次输入包括状态、模式和原始指令共 43 个 float，输出为位置、速度、增益和前馈共 80 个 float。使用原生对照时 PRISTINE、OFF、SI、POLICY、R1、R2-SI、R2-POLICY 独立编译。循环加载同一模型，按毫秒对齐物理时钟，不把进程通信耗时计入仿真时间。使用容器运行时需让管道程序能够读到正确的权重。未构建整个 ROS 工作区。

### 另一条复测路径

接上文。额外干扰和内部状态观测使用 `bridge.cpp`，策略由 Python ONNX Runtime 推理，候选用同一个 C++ 头文件。起步前，向测试桥补入最后一帧中性策略输出以匹配原生初值。测试桥与原生实现可能受浮点精度和算子影响而出现轨迹差异，两个结果都保留。R2 桥从历史头文件构建。同一试验文件只允许新建，以免中断重跑混合两次的记录。

```bash
for name in stress_si stress transverse sampled; do
  python "$P/verify.py" --suite "$name" --output "$D/bridge"
done
git archive "$PREV" "$REL/precision/bridge.cpp" | tar -x -C "$OUT/r2"
c++ -std=c++17 -O2 -fPIC -shared "$OUT/r2/$REL/precision/bridge.cpp" -o "$OUT/r2.so"
for test in lateral rolling; do
  python "$P/load_sweep.py" --prior-lib "$OUT/r2.so" "$test" "$D/bridge/$test.jsonl"
done
python "$P/traction.py" --prior-lib "$OUT/r2.so" "$D/bridge/traction.jsonl"
python "$P/review.py" "$D"
```

### 可选重绘

需可用的 MuJoCo OpenGL 后端、Pillow、中文和拉丁字体及带 libx264 的 FFmpeg。录制前会把四例在相同的原生环境重跑，逐项比对刚生成的 `$D` 表格。跨硬件时用本机重跑的整套数据。不要混用仓库和本地结果。

```bash
python -m pip install Pillow
export CJK_FONT=/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc
export LATIN_FONT=/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf
python "$P/replay.py" "$D" --video
python "$P/capture.py" "$OUT/bin" "$D"
python "$P/compare_load.py" "$D" --video
```

`S10-SI.mp4` 用同一机位和 1 倍速度比较原版与 R3，各轮的接地条以 40 ms 平均法向力超过 10 N 为显示条件。`S10-R3.mp4` 以约 2 倍速度比较 R2 和 R3。每段结束时标注 END，额外停留 18 帧。橙色仅用来标示台阶，图表数值全部从轨迹重算。额外载荷用动力学参数模拟，画面不显示附加物体。省略 `--video` 可只输出静帧。两段都是静音仿真回放。
