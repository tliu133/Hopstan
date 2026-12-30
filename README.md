# Hopstan

摆臂约束的平面单腿跳跃机器人：SLIP 建模和电机选型、MuJoCo 仿真、Raibert 跳跃控制、
UKF 状态估计、反作用轮姿态控制，以及通过 CAN-FD 控制真机的 1 kHz 程序。

控制器只有一份 C++ 代码，通过同一个接口 `RobotIo` 接 MuJoCo 或真机。

**现状：全部结果来自仿真，机器人还没有装好，真机一栏都是空的。** 模型里标了 `(est)`
的参数是估计值，要用真机辨识的结果替换（见 [HW_TODO.md](HW_TODO.md)）。

## 结果

表格由 `python -m tools.results_table --update` 从 `bench/results/` 生成，不手填。

<!-- results:begin -->
| 指标 | 目标 | 仿真 | 真机 |
|---|---|---|---|
| 整机质量 | 0.9 kg | 0.9 kg（模型参数，不是结果） | 未测 |
| 连续跳跃 | 200 次以上 | 300 跳后按设定停止，没有失败（18 cm） | 未测 |
| 最高腾空高度 | 18 cm | 20.6 cm | 未测 |
| 高度保持误差 RMS | 1.2 cm | 0.32–0.34 / 0.27–0.34 / 0.47–0.68 cm（18 cm，0 / 0.3 / 0.6 m/s） | 未测 |
| 前进速度 | 0.6 m/s | 指令 0.6 时平均 0.50–0.51 m/s | 未测 |
| 控制周期 | 1 kHz | 不适用 | 未测 |
| 仿真和真机的高度差 | 小于 2 cm | 不适用 | 未测 |
| 腾空俯仰误差 RMS，轮子锁住 → 开启 | 11° → 3° | 2.6–3.1° → 0.8–0.9°（6 cm）；锁住 13–20 跳后摔倒，开启 1.4–1.5°（18 cm） | 未测 |
| 高度估计误差 RMSE | 0.8 cm（对比视频） | UKF 0.27–0.41 cm，EKF 0.28–0.41 cm（对比仿真真值） | 未测 |
<!-- results:end -->

- 腾空高度的定义：腾空顶点时，腿处于着地长度时脚离地的高度。
- 仿真的每一项用 3 个随机种子（传感器噪声和零偏不同），表里是范围。最高高度只跑了 1 个种子。
- “前进速度”有约 0.1 m/s 的稳态误差，脚的落点积分项增益取得很小，没有完全消除。
- 轮子锁住时：6 cm 能一直跳，10 cm 有的种子会摔倒，18 cm 都会摔倒。所以同一高度下“锁住和开启”的
  对比只能在低高度做，这一点真机实验要先确认。

### 仿真得出的硬件要求

- **绳子要够硬。** 折算到电机侧的绳子刚度从 15 降到 12 N·m/rad 还能跳，降到 10 会摔倒，告诉控制器
  真实刚度也没用。装好绞盘后先测这一项。
- **髋电机的峰值电流和膝电机一样大**（18 cm 时都接近 20 A 上限）。绳子绕过髋轴，膝电机的力矩会
  作用到髋上，髋电机要抵消它。选型时两个电机要按同样的要求选。
- **指令延迟 1–3 ms 都能跳**，质量加 0.1 kg、绞盘摩擦加倍、力矩常数低 10%、地面摩擦系数降到 0.5
  也都能跳。每种情况只跑了一个种子，见 `bench/results/sim/robustness.json`。

## 目录

| 目录 | 内容 |
|---|---|
| `matlab/` | SLIP 仿真、选型扫描、力矩转速图、着地角扫描。MATLAB 和 Octave 都能运行 |
| `params/` | 所有参数。模型、控制器和脚本读同一个文件 |
| `sim/` | MuJoCo 模型生成、仿真后端、日志回放 |
| `control/` | 腿运动学、状态机、高度/速度/姿态控制、UKF 和 EKF、反作用轮、安全监控、日志 |
| `hw/` | SocketCAN 后端、协议编解码、实时设置、同步 LED |
| `apps/` | `hopstan_sim`、`hopstan_hw`、`hopstan_bench` |
| `tools/` | 指标计算、仿真实验、参数辨识、仿真真机对比、视频追踪、画图 |
| `tests/` | GoogleTest 和 pytest |

驱动板和传感器节点的固件在另一个仓库 canfd-joint-actuator（私有）。`hw/` 用那个仓库里由
`actuator.dbc` 生成的代码编译，所以这里没有报文定义的副本。没有那个仓库时，只是不编译
`hopstan_hw` 和 `hopstan_bench`，其余都能用。

## 编译和测试

需要 CMake、Ninja、支持 C++17 的编译器、Eigen 3、GoogleTest、Python 3.11 以上。

```bash
sudo apt install cmake ninja-build g++ libeigen3-dev libgtest-dev
pip install -r requirements.txt            # MuJoCo 的库也来自这里
cmake -B build -G Ninja                    # 固件仓库不在 ../canfd-joint-actuator 时加 -DACTUATOR_DIR=...
cmake --build build
ctest --test-dir build
python -m pytest
```

`tests/py/test_hardware_loop.py` 让 `hopstan_hw` 和固件仿真器 `actuator_sim` 通信，要先在固件仓库里
编译它；没有时自动跳过。

## 仿真

```bash
./build/hopstan_sim --height 0.18 --speed 0.3 --hops 60 --log hop.csv
python -m tools.metrics hop.csv            # 高度误差、俯仰误差、估计误差、电流
python -m tools.plot_log hop.csv --from 8 --to 10
python -m sim.replay hop.csv --slow 4      # 或 --video hop.mp4
python -m tools.experiments                # 全部仿真实验，约 1 分钟
```

`--set section.key=value` 临时改参数；`--plant` 只改被控对象，控制器不知道，用来试鲁棒性。
`leg`、`body`、`contact`、`capstan` 等写进 XML 的参数，要另外用 `sim/build_model.py --set` 生成模型。

## 控制器

每 1 ms：读三个电机、IMU → UKF 预测（支撑期用腿的运动学修正）→ 状态机 → 指令。

- **高度**：支撑期是虚拟弹簧，从最低点开始加一个推力。推力由每跳的能量损失估计和上一跳的高度误差决定。
- **速度**：脚的落点 = `v·Ts/2 + k·(v − v目标)` 加一个很小的积分项。
- **俯仰**：支撑期用髋力矩，限制在摩擦锥内；腾空期用反作用轮，并抵消摆腿的反力。
- **估计**：状态是高度、两个速度、俯仰、陀螺零偏。摆臂编码器只用来对比，不进控制器。
- **安全**：关节限位、电流有效值、俯仰、丢帧、驱动器故障、手动停止。触发后腿只加阻尼，0.5 s 后断开。

## 真机

步骤和每一步的通过标准在 [HW_TODO.md](HW_TODO.md)。

```bash
sudo ip link set can0 up type can bitrate 1000000 dbitrate 5000000 fd on
./build/hopstan_hw --behavior monitor
./build/hopstan_hw --behavior zero         # 每次拆装以后做一次
sudo ./build/hopstan_hw --behavior hop --height 0.05 --hops 10 --log hop.csv
```

程序先把腿移到着地姿态，按回车开始，再按回车或 Ctrl-C 停止。
