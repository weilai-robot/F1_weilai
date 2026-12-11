# F1 SuperMimic 29 关节行走

`super_29` 同时内置 `exp_sm_f1_4.2`、`exp_sm_f1_4.3` 与 `exp_sm_f1_4.4s` 三套速度策略，存放在
`src/module/control_module/policy/super_29/v4.2/`、`v4.3/` 和 `v4.4/`。在 `rl_x1.yaml`（真机）或
`rl_x1_sim.yaml`（仿真）中修改 `controllers.super_29.active_model`（`"4.2"` / `"4.3"` / `"4.4"`，默认 `"4.3"`）
即可一键切换并重启生效，无需重新编译。`params.yaml` 记录模型和原始权重的 SHA-256，
以及训练关节顺序、默认姿态、逐关节动作缩放和 PD 参数。

## 模式和手柄

- 按现有流程进入 `stand`，再按 **Y** 进入 `super_29`。控制器用零速度完成 200 ms 命令交接。
- 按住 **LB** 启用摇杆。左杆前后、左右分别控制前进和侧移，右杆横向控制偏航。
- 松开 **LB** 会开始减速至零。指令超过 200 ms 未更新时，控制器按同样的变化率减速。
- **A** 返回站立，**Back** 进入保持，**Start** 切到 idle。**X** 对应原行走控制器。

绝对速度范围由 `rl_x1.yaml` 和 `rl_x1_sim.yaml` 的 `super_29.command_conf` 配置。
前后速度为 −0.40 至 +0.60 m/s，侧移为 ±0.40 m/s，偏航为 ±1.00 rad/s。

## 模型接口和验证

控制器在独立线程以 50 Hz 推理，主循环以 1 kHz 发布最新关节命令。ONNX 接收 `obs[1,468]`，依次为骨盆重力投影、
骨盆角速度、相对关节角、关节角速度和上一拍动作。这五个观测项各包含从旧到新的五帧，
末尾接 `[vx, vy, wz]`。输出 `actions[1,29]` 与参数文件的关节顺序一致。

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
  468 维 `float32` 输入。CSV 的 `bin_index` 从 0 开始，每帧在 BIN 中占 1872 字节。

两类文件由后台线程写入。CSV 的 `requested_frame` 可用于识别采样缺口。
