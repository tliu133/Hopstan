# 只能在真机上做的事

固件和驱动板本身的检查（引脚、过流、第一次上电等）在 canfd-joint-actuator 的 HW_TODO.md 里，先做完
那一份。下面的结果存进 `bench/results/robot/`，然后运行 `python -m tools.results_table --update`。

## 装配

| 编号 | 事项 | 通过标准 |
|---|---|---|
| R-01 | 称整机质量（不含摆臂），写进 `bench/results/robot/weight.json`：`{"kg": 0.xxx}` | 和参数文件一致，否则改参数 |
| R-02 | 从 CAD 或实测更新 `params/nominal.toml` 里的长度、质量、转动惯量、质心、IMU 位置 | 不再有相关的 `(est)` |
| R-03 | 设置每块驱动板的节点号和 `motor_profile`，断电重启 | `hopstan_hw` 不报 kt 不一致 |
| R-04 | `--behavior monitor`，用手转每个关节和摆臂 | 方向和约定一致，否则改 `[hw]` 里的 `*_dir`、`imu_*` |
| R-05 | 确认绳子的绕向 | 髋单独转时，膝电机的读数变化方向和 `cable_sign` 一致 |
| R-06 | 腿折到限位、竖直向下、机身水平、脚着地，运行 `--behavior zero` | 每次上电都要从接近这个姿态开始，膝电机的圈数才对 |

方向约定：x 向前，z 向上。腿角为正时脚在髋的前方，俯仰为正时机头抬起，膝角为正时小腿向前折。

## 辨识

先固定好机器人，限流从小开始。每条 `identify` 命令加 `--save` 会写入 `params/identified.toml`，之后
所有程序用 `--params params/identified.toml`。

| 编号 | 实验 | 命令 |
|---|---|---|
| R-10 | 力矩常数：杆压在厨房秤上，记下十个读数 | `hopstan_bench --test levels --motor hip`，`tools.identify levels ... --lever 0.1 --grams ...` |
| R-11 | 转子惯量和摩擦：电机空载（绳子和腿拆下） | `hopstan_bench --test coast --motor knee`，`tools.identify coast` |
| R-12 | 指令延迟：电机空载 | `hopstan_bench --test step`，`tools.identify step` |
| R-13 | 绞盘摩擦：装上腿，脚悬空，`--amplitude` 不要碰到限位 | `hopstan_bench --test sweep`，`tools.identify sweep` |
| R-14 | 绳子刚度：膝关节卡死 | `hopstan_bench --test stretch`，`tools.identify stretch` |
| R-15 | 接触参数：从约 5 cm 落下 | `hopstan_hw --behavior drop --log drop.csv`，`tools.identify drop` |

R-14 的结果低于约 12 N·m/rad 时，仿真里跳不起来：先把绳子换粗、缩短或加预紧。
反作用轮的惯量和摩擦也用 R-11 的方法测，`--motor wheel`。

## 第一次跳

| 编号 | 事项 | 通过标准 |
|---|---|---|
| R-20 | 断开电源、拔掉 CAN、按 Ctrl-C，各试一次 | 腿变软，驱动器在 20 ms 左右后停止出力 |
| R-21 | `--behavior stand`，扶住摆臂不让它绕圈 | 能撑住自重，不抖 |
| R-22 | `--behavior squat` | 腿长跟随，没有触发安全停止 |
| R-23 | `--behavior drop`，再用 `tools.compare drop` 对比仿真 | 腿长和回弹高度接近，不接近就先查摩擦和延迟 |
| R-24 | `--behavior hop --height 0.03 --hops 5`，再慢慢加高 | 每次加高前看电流和温度 |

## 实验

日志用 `--log`，条件写在 `--note` 里（地面、电压、摆臂长度、温度）。日志旁边保存参数文件和
`git describe --always --dirty` 的结果。

| 编号 | 实验 | 做法 | 结果文件 |
|---|---|---|---|
| E-2 | 连续跳跃 | `--height 0.10 --hops 1000`，跳到失败或手动停止 | `tools.metrics log.csv --out .../continuous.json` |
| E-3 | 最高高度 | 每次加 2 cm，每个高度至少 30 跳 | 能跟上的最高一次：`max_height.json` |
| E-4 | 高度保持 | 0、0.3、0.6 m/s，各至少 70 跳 | 0.6 m/s 那次：`height_hold.json` |
| E-5 | 控制周期 | 任意动作跑 10 分钟，`--duration 600` | `loop_timing.json` |
| E-6 | 仿真对真机 | 几个高度各一份日志 | `tools.compare hop a.csv b.csv --save` |
| E-7 | 反作用轮 | `--wheel on` 和 `--wheel locked`，各至少 60 跳，从 5 cm 开始 | `wheel_on.json`、`wheel_locked.json` |
| E-8 | 估计精度 | 240 fps 视频，日志里要有 `--led` | `tools.video_track clip.mov log.csv ... --save` |

E-8 的 LED 接在电脑能用 `/sys/class/leds/*/brightness` 控制的引脚上，每 50 ms 按伪随机序列亮灭。
`tools/video_track.py` 开头说明了怎么量标记点、尺子和 LED 在画面里的位置。

## 还没有验证的假设

- 实时性：现在只在普通 Linux 上和固件仿真器通过 UDP 通信测过，没有用过 CAN 适配器和实时内核。
- 仿真假设脚只在切向滑动。摆臂让脚走圆弧，每次支撑期脚会侧滑约 9 mm，真实的 TPU 脚垫可能不一样。
- 总线负载约 58%（固件仿真的结果）。数据段降到 2 Mbit/s 时放不下 1 kHz 的全部报文。
- 接触刚度、摆臂轴承摩擦都是估计值。
