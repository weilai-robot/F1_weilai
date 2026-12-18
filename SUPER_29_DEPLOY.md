# F1 SuperMimic 29 关节行走

`super_29` 的两套速度策略存放在 `src/module/control_module/policy/super_29/`。
真机使用 `rl_x1.yaml`，仿真使用 `rl_x1_sim.yaml`。两份配置中的
`controllers.super_29.active_model` 当前均为 `"6.5run"`。

| 配置值 | 策略子目录 | 训练实验 |
|---|---|---|
| `"4651"` | `v4651/` | `SL46-40k` + `R51-80k` 速度门控融合 (`super_29_4651.onnx`，切换带 `0.85–1.05 m/s`，468D) |
| `"6.5run"` | `v65run/` | `6.5`（原地 469D run_mode）+ `6.5b`（前向慢跑 468D）单一路由 ONNX (`super_29_65run.onnx`，`run_mode >= 0.5` 原地 / `< 0.5` 前向，469D) |

每个目录中的 `super_29.onnx`（6.5run 为 `super_29_65run.onnx`）和 `params.yaml` 配套使用。参数文件记录模型和原始权重的 SHA-256、
训练关节顺序、默认姿态、逐关节动作缩放和 PD 参数。安装目录已有对应文件时，修改配置后重启生效。
在训练仓库根目录运行下列命令，可以单独验证指定模型的 RT 部署仿真，保持两份配置的默认选项不变。

```sh
python tools/replay_f1_rt_deploy_sim.py --model 6.5run --forward-speed 0.60 --after-only --out czy/sm_exp/artifacts/exp_sm_f1_6/6.5run/rt_tests
```

四项步态检查覆盖首步响应、拖尖、行走净空和停稳。请同时检查 CSV 中的 `cmd_vx` 与 `act_vx`，确认行走期间能持续跟速。

## 模式和手柄

- 按现有流程进入 `stand`，再按 **Y** 进入 `super_29`。控制器用零速度完成 200 ms 命令交接。
- 按住 **LB** 启用摇杆。左杆前后、左右分别控制前进和侧移，右杆横向控制偏航。
- 松开 **LB** 会开始减速至零。指令超过 200 ms 未更新时，控制器按同样的变化率减速。
- 在 `stand` 下按一次 **RT**（右扳机）运行定时前进流程：零速等待 `rt_walk_conf.wait_seconds`（默认 5 s），以 `forward_speed`（默认 0.60 m/s）前进 `forward_seconds`（默认 5 s），再零速停稳 `settle_seconds`（默认 8 s）后保持在 `super_29` 主动平衡站立。松开 RT 后才能再次触发。
- 在 `stand` 下按一次 **LT**（左扳机）运行定时原地踏步流程：零速等待 `lt_jog_conf.wait_seconds`（默认 5 s），随后以 `run_mode=1` 原地踏步 `jog_seconds`（默认 5 s），再零速停稳 `settle_seconds`（默认 8 s）后保持在 `super_29` 主动平衡站立。LT 需要 469D 的 `6.5run` 模型；`4651` 无 `run_mode` 输入时会被忽略并打印告警。松开 LT 后才能再次触发。
- **A** 返回站立，**Back** 进入保持，**Start** 切到 idle。**X** 对应原行走控制器。

绝对速度范围由 `rl_x1.yaml` 和 `rl_x1_sim.yaml` 的 `super_29.command_conf` 配置。
前后速度为 −0.40 至 +0.60 m/s，侧移为 ±0.40 m/s，偏航为 ±1.00 rad/s。RT/LT 定时流程使用 `rt_walk_conf` / `lt_jog_conf` 的独立速度与时长配置。

## 模型接口和验证

控制器在独立线程以 50 Hz 推理，主循环以 1 kHz 发布最新关节命令。ONNX 接收 `obs[1,468]`（`4651`，`run_mode` 之前的旧接口）或 `obs[1,469]`（`6.5run`，末尾多一维 `run_mode`），依次为骨盆重力投影、
骨盆角速度、相对关节角、关节角速度和上一拍动作。这五个观测项各包含从旧到新的五帧，
末尾接 `[vx, vy, wz]`（`6.5run` 为 `[vx, vy, wz, run_mode]`，`run_mode >= 0.5` 路由到 6.5 原地分支、`< 0.5` 路由到 6.5b 前向分支）。输出 `actions[1,29]` 与参数文件的关节顺序一致。

真机配置在上位机对上身 IMU 的陀螺仪和加速度计运行持续门控 Mahony 重力估计（`gravity_source: accel_gyro_filter`），
消除 DCU 固件四元数假倾角偏置，再经腰部关节运动学反算骨盆观测；仿真配置直接使用骨盆 IMU 四元数（`gravity_source: quat`）。
并联脚踝采用宽松 50 Hz 目标限幅（`pitch ∈ [-0.45, +0.50]`、`roll ∈ [-0.40, +0.40]`，保留正常步行 PD 平衡力矩）
叠加 1 kHz 实测状态耦合边界软墙保护，确保不触发曲柄奇异和 FK 越表卸力。
腰部横滚策略目标限幅收紧为 `[-0.25, +0.25]`，与 `lumbar_guard_conf` 实测急停阈值（`roll ∈ [-0.31, +0.295]`、`pitch ∈ [-0.22, +0.75]`、`50 ms` 防抖且回拉不累加）彻底解耦，避免惯性超调误卸力。
在 Linux 带仿真编译的安装目录中用 `run_sim.sh` 检查三轴、松键、断连和模式退出。
`run_main.sh --check-only` 可检查真机部署环境和模型路径。

## 诊断记录

每次进入 `super_29` 自动记录接下来的 20 秒，50 Hz 正常推理时最多 1000 帧。
退出后停止接收该次模式的新帧，后台写盘会处理已送入推理的帧。每次进入生成一对同名时间戳的文件：

- `test_logs/data_csv/walk_diag_super29_<YYYYMMDD_HHMMSS>.csv` 记录时间、摇杆指令、原始 IMU、
  骨盆观测、关节反馈、策略动作、限位前后目标、上一拍关节命令和腰腿电机力矩。
  真机电机数据来自启用 `actuator_debug` 的 DCU，缺失或过时的值写为 `nan`。
- `test_logs/data_csv/t_m/tm_obs_input_super29_<YYYYMMDD_HHMMSS>.bin` 连续存放实际送入 ONNX 的
  `float32` 输入（468D 模型每帧 1872 字节；469D `6.5run` 每帧 1876 字节）。CSV 的 `bin_index` 从 0 开始。

两类文件由后台线程写入。CSV 的 `requested_frame` 可用于识别采样缺口。
