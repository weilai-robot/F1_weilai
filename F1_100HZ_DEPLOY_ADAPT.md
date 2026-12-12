# F1 100 Hz 模型部署适配（F1_X1method_100hz）

本分支基于 `origin/main`（`9b20ca6`）合入 50 Hz 的特性（`origin/F1_X1method_50hz` = `d546ea4`：X 键 constant/gear、站立→行走过渡、walk_diag CSV、data_file_logger），并把 `rl_walk_leg` 改造为 **100 Hz** 模型部署：10 ms 推理、66 帧历史按 20 ms 抽取、模型可整块注释切换的 ONNX+增益配置。

## 1. 模型与权重

| YAML 块 | 任务 | iteration | ONNX 文件 | 权重 sha256 | 增益路线 |
|---|---|---|---|---|---|
| `r11_6000` | TASK_20261125_569 | 6000 | `rl_walk_leg_r11_6000.onnx` | `f0303537…e58c004` | 辨识前 |
| `r13_1500` | TASK_20261127_171 | 1500 | `rl_walk_leg_r13_1500.onnx` | `f9122f62…74cba994` | 辨识后 |
| `r13_2000` | TASK_20261127_171 | 2000 | `rl_walk_leg_r13_2000.onnx` | `50833d48…9b126452` | 辨识后 |
| `r14_6000` | TASK_20261130_115 | 6000 | `rl_walk_leg_r14_6000.onnx` | `161226c5…2097eb318` | 辨识后 |
| `r15_A_8500` | TASK_20261203_1144 | 2500（r14 6000 + 2500） | `rl_walk_leg_r15_A_8500.onnx` | `afe27b62…4840ef21` | 辨识后，A 组并联踝限幅 |
| `r18_7500` | exp-20261207-002 | 1500（r14 6000 + 1500） | `rl_walk_leg_r18_7500.onnx` | `3764ea7c…b446f0` | 辨识后，R18 低抬脚 |
| `t361_9500` | TASK_20261211_361 | 2000（T218 7500 + 2000 = 9500） | `rl_walk_leg_t361_9500.onnx` | `844c3225cc10f099f92538955fc1f48e54a907e9d3694ebbe3b9ce0ffc5f75d9` | 辨识后 |
| `t218_lag25_9500` | server_stage2_from_t218_lag25_20261211 | 2000（T218 7500 + 2000 = 9500） | `rl_walk_leg_t218_lag25_9500.onnx` | `b6891e2f1f80c0b1e3e83ed7fddd48967d34c4574e8b08c435d405d5bb084d9e` | 辨识后 |

- 导出方式：`ActorCriticF1Equivariant.act_inference()`（含镜像对偶平均）整体入图，固定 batch 1，`input float32[1,3102]`（66 帧 × 47，最旧帧在前）、`output float32[1,12]`、opset 11。脚本：`tools/onnx_export/export_f1_equivariant_onnx.py`。
- 数值对齐（PyTorch vs onnxruntime 1.23.2，34 组输入含全零/±100 边界）：最大绝对差 9.2e-5 ~ 1.8e-4，对应缩放相对差 ≤2e-5；每份 ONNX 旁有 `.export.json` 记录。
- T361 / lag25 本次导出分别验证 35 组输入，最大绝对差为 `0.0001068115234375` / `0.000152587890625`；来源：对应 `.export.json` 的 `verify_samples` / `max_abs_diff_torch_vs_onnx` 字段。
- 血缘提醒：`r13_1500/2000` 属 TASK_20261127_171（该任务余额中断在 3400），其 sidecar 为事后重建、`parent: null`；r13 正式验收权重是 TASK_20261127_488，不在本部署配置内。r11 为辨识前物理模型（`identification_sha256: null`）。

## 2. 增益与姿态

顺序：`hip_pitch / hip_roll / hip_yaw / knee_pitch / ankle_pitch / ankle_roll`（左右同值，写入 YAML 时各重复两遍）。

| 路线 | Kp | Kd |
|---|---|---|
| 辨识前（r11） | `[65, 88, 100, 81, 40, 100]` | `[6.5, 6.5, 13, 6.5, 1.5, 5.5]` |
| 辨识后（r13/r14/r15 A/r18/T361/lag25） | `[70, 70, 90, 90, 60, 45]` | `[9.5, 9.0, 4.2, 7.0, 4.3, 2.3]` |

`init_state = [-0.28649936, 0, 0, 0.49, -0.20350064, 0]`（各模型共用）；`action_scale 0.5`；obs_scales lin 2 / ang 1 / dof_pos 1 / dof_vel 0.05 / quat 1；`cycle_time 0.7`；`cmd_threshold 0.05`；clip 100/100。

## 3. 切换方法

`src/module/control_module/cfg/rl_x1.yaml`（及 `rl_x1_sim.yaml`）的 `rl_walk_leg` 下有模型块，**整块注释切换**：

```yaml
    # --- 组 1: r11_6000（辨识前增益） ---
    # model_label: r11_6000
    # policy_file: cfg/control_module/policy/rl_walk_leg_r11_6000.onnx
    # stiffness: ...
    ...
    # --- 组 9: t361_9500（GM T361） ---
    model_label: t361_9500
    policy_file: cfg/control_module/policy/rl_walk_leg_t361_9500.onnx
    stiffness: ...
    damping: ...
```

启用哪组就把该组四行取消注释、把当前组注释掉；安装后 cfg 位于 `build/install/bin/cfg/control_module/`。离线验收可用 `tools/offline_replay/set_model.py --yaml <cfg> --model r14_6000` 自动切换（只改写未注释的有效行）。

真机与仿真配置当前均默认 `t361_9500`；`t218_lag25_9500` 为同父模型的服务器对照。两者均来自 T218 的 7500 累计轮，新增 2000 轮，累计 9500，不能与旧 `stage1_v2_9000` / `stage2_v2_11500` 混淆。可整块切换组 9/10，或运行 `python tools/offline_replay/set_model.py --yaml src/module/control_module/cfg/rl_x1.yaml --model t218_lag25_9500`（仿真配置需单独切换）。

本次集成保持原部署设置：真机目标角联合投影关闭、两路软件 LPF 关闭；仿真投影仅对 `r15_A_8500` 生效。训练中的 7 ms 踝滞后不代表本次开启部署 LPF，训练 `yaw_hold=True` 也不代表本次增加部署航向注入。两模型的唯一训练配置差异为动作/反馈延迟上界 30 ms 与 25 ms。

来源与验证：每个新 ONNX 的 `.source.json` 记录父模型、累计轮数、训练提交、延迟及 SHA256；`.export.json` 记录 ONNX 检查及 PyTorch 数值对齐结果。lag25 保留原始 runner sidecar；T361 原始 sidecar 未由 GM 提供，来源使用 GM 任务绑定与固定提交配方。本次只核对权重、导出与配置，不代表已通过仿真五门或真机验收。

## 4. 100 Hz 时序与历史取帧

- 底层 1 kHz（`control_frequecy: 1000`），`decimation: 10` → 每 10 ms 推理一次。
- 历史缓冲 `(num_hist-1)*history_stride+1 = 131` 帧：每推理拍 append 一帧，ONNX 输入取 `[::2]` 共 66 帧，帧距 20 ms、窗口 1.30 s、最新帧必含 —— 与训练 `f1_target_speed_ramp_100hz`（deque 131 帧、`[::2]`）一致。
- 进入/重入行走时历史清零（零前缀，含上一动作段）并相位归零，随后首帧强制推理（对齐训练 reset）。
- 相位按策略步推进（0.01 s/拍），指令范数 ≤ `cmd_threshold` 或超时时归零。
- 启动日志示例（每个模型一条）：

```
[rl_model] label=r14_6000 file=cfg/control_module/policy/rl_walk_leg_r14_6000.onnx input0=[1,3102] output0=[1,12] decimation=10 history_stride=2 num_hist=66 frame_spacing_ms=20 window_ms=1300
```

## 5. 滤波

- 串联位置 LPF 与并联踝力矩 LPF 拆成两路独立开关：`lpf_conf.serial_enabled` / `lpf_conf.ankle_enabled`（未配置时继承 `enabled`），并可分别给 `wc/ts` 与 `ankle_wc/ankle_ts`。
- 真机配置默认两路全关。辨识版训练侧开启了踝力矩 7 ms 低通，`ankle_wc: 142.857`（≈1/7 ms）仅作开启时的参考值。

## 6. X 键与站走重入（沿用 50 Hz）

- `joy_x1.yaml` 的 `walk_cmd_source: constant|gear`：X（button 2）进入行走，constant 模式固定 `linear-x: 0.4`，gear 模式按摇杆档位；再按 X 退出（发零速 + `/stand_mode`）；`cmd_timeout_s: 0.25` 超时清零；`/walk_leg_active` 本地状态确认与 `/walk_joystick_source` 发布沿用 50 Hz 实现。
- 站走重入：`RestartController` 清零历史/相位 + 首帧强制推理，交接过渡 `duration_s: 0.3`（串联位置/Kp/Kd 线性过渡；并联踝增益降到 0 期间保持站立位置目标并引入策略力矩）。

## 7. 构建（tare-codex 服务器）

- 环境：conda `/home/robot/Anaconda/envs/F1/ros_humble`（rclcpp 16.0.18）；`AMENT_PREFIX_PATH`/`CMAKE_PREFIX_PATH`/`PKG_CONFIG_PATH`/`LD_LIBRARY_PATH` 指向该 env；AimRT v1.7.0（FetchContent）；编译参数 `-DCMAKE_POLICY_VERSION_MINIMUM=3.5 -DPython3_EXECUTABLE=$R/bin/python3 -DCMAKE_CXX_FLAGS_RELEASE="-O3 -DNDEBUG -Wno-error=pedantic"`。
- 构建结果：`BUILD_RC=0`（增量），产物 `build/install/bin/aimrt_main`、`libpkg1.so`、`cfg/control_module/policy/rl_walk_leg_r*_*.onnx` 均已安装。
- 服务器运行注意：仓库预编译 `libruckig.so` 需 GLIBC 2.32+（本机 2.31），离线回放在 `LD_LIBRARY_PATH` 前置一个仅含本机编译同 SONAME 的隔离目录（`/usr/local/lib/libruckig.so`，GLIBC≤2.15）解决；**不改动部署产物本身**，真机环境按原有库使用。

## 8. 离线回放验收（服务器，ControlModule-only）

方法：`tools/offline_replay/` —— `replay_100hz.yaml` 只加载 ControlModule；`replay_feeder_100hz.py` 以 ROS2 发布 `/joint_states`、`/imu/data`、`/cmd_vel_limiter` 并按 0.2 s zero → 1.4 s stand → 2.6 s walk(0.4 m/s) → 4.2 s stand（退出）→ 5.6 s walk（重入）触发模式，采集 `/joint_cmd`；`run_acceptance.sh` 逐模型切换 YAML 并收集 `walk_diag` CSV 与 `tm_obs_input` `.bin`；`analyze_replay_acceptance.py` 出 `acceptance_summary.json`。增益映射检查从 walk 触发后 0.5 s 起改为 1.3 s 起（状态切换回调 1 s 节拍 + 0.3 s 交接过渡：12-02 复跑在 0.5 s 口径下分别出现 r13_1500 / r14_6000 过渡尾部误报）。

结果（2026-12-01，四模型全部 `pass`）：

| 检查项 | r11_6000 | r13_1500 | r13_2000 | r14_6000 |
|---|---|---|---|---|
| 启动日志 label/ONNX/shape/20ms/1.3s | ✅ | ✅ | ✅ | ✅ |
| 增益映射（8 串联=kp/kd；4 踝=0/0） | ✅ | ✅ | ✅ | ✅ |
| `/joint_cmd` 更新节拍 | 10.62 ms | 10.27 ms | 10.34 ms | 10.51 ms |
| walk_diag 会话数 / 节拍 / 标签 | 2 / 10.00 ms / 对 | 2 / 10.00 ms / 对 | 2 / 10.00 ms / 对 | 2 / 10.00 ms / 对 |
| 零前缀历史复位（进入+重入） | 2 次 | 2 次 | 2 次 | 2 次 |

说明：`walk_diag` 会话一为首次进入行走（~1.6 s / 160 行），会话二为重入（~2.5 s / 252 行）；每会话首行时间戳间隔均值 9.99–10.00 ms，即 100 Hz 推理节拍。

### 8.1 ONNX 输入 `.bin` 记录（`tm_obs_input`，与 X1 同格式）

- 内容：每个推理拍将**实际送入 ONNX 的输入**（历史抽帧和裁剪后的 `observations_`）按帧追加到 `test_logs/data_csv/t_m/tm_obs_input_<时间戳>_<纳秒>.bin`；裸 `float32`、无表头，帧长按实际输入长度分配（66×47=3102 → 12,408 B/帧）。2026-12-12 起，真机与仿真配置均设置 `diag_record_every_control_tick: false`，CSV 和 BIN 同步按推理节拍采样（`control_frequecy: 1000` / `decimation: 10` = 100 Hz），文件名纳秒后缀取自第一帧采样时刻。此模式仅记录推理拍，CSV 沿用原有 100 Hz 表头，不附加 `sample_index` / `policy_inference`；若改回控制拍采样，则继续附加这两列并在 BIN 中记录非推理拍的保持输入。
- 会话：进入行走（包括零指令等待）开始记录。CSV 用 `diag_max_duration_s: 30`，BIN 用 `tm_max_duration_s: 30`，两者上限均为 30 s / 3000 个采样拍，无丢帧时 BIN 为 37,224,000 B；缺省不配置 `tm_max_duration_s` 时保留旧的 10 s 行为。退出行走、原有超限/下电停录条件触发时仍会提前结束；重新进入行走新建文件。`.bin` 与 `walk_diag` CSV 的计数和关闭条件独立，写盘失败只打日志。会话号在状态切换时（MainLoop 控制线程）切换，`EnqueueTmFrame()` 接收会话号并记录本会话 `attempted`（每拍尝试）与 `dropped`（环形缓冲满）；采样开始前为结算预留独立队列位置；达到上限、退出行走或进程正常退出时发布最终计数。后台排空该会话的帧后结算。结束队列满时只跳过该会话的 .bin 采样，并在后台报告 session_queue_full。
- 完整性：每个会话输出一条 `[tm_obs_input] finished|INCOMPLETE file=… session_id=… attempted=… written=… dropped=… reason=…` 日志（打开失败为 `open_failed`，整段无帧为 `no_frames`）。验收仅在该行 `finished`、`dropped=0`、`attempted==written` 且文件字节数 `==written×12,408` 时，才把 `.bin` 用于连续逐帧对齐；否则标 `INCOMPLETE`，控制线程照常运行。
- 验收：回放 `stand → walk → stand → walk` 各生成两份 `.bin`；`analyze_replay_acceptance.py` 先过上述完整性门，再用 `walk_diag` 推理拍复原 47 维原始 obs，按 stride 2 组 66 帧窗口并 clip，与 `.bin` 逐帧比对，同时核对非推理拍的输入是否与上一推理拍字节一致。丢帧/失败路径可用 `F1_TM_TEST_STALL_MS=<毫秒>`（默认 0 关闭）在新会话开文件前暂停 `.bin` 排空（`walk_diag` 不受影响）来复现；打开失败可用只读 `test_logs/data_csv/t_m` 复现。

历史结果（2026-12-02，日志按 100 Hz 采样时四模型全部 `pass`）：

| 检查项 | r11_6000 | r13_1500 | r13_2000 | r14_6000 |
|---|---|---|---|---|
| 两会话 `.bin` 帧数 | 160 / 252 | 160 / 253 | 160 / 252 | 160 / 254 |
| 与 `walk_diag` 重建输入逐元素最大误差 | 5.0e-5 | 5.0e-5 | 5.0e-5 | 5.0e-5 |
| 长回放 `.bin` 帧数 / 字节 | 1000 / 12,408,000 | 1000 / 12,408,000 | 1000 / 12,408,000 | 1000 / 12,408,000 |
| 长回放 `walk_diag` 行数（继续记录） | 1160 | 1160 | 1160 | 1160 |

`replay_feeder_100hz.py ... long` 提供 11.6 s 连续行走：`.bin` 以当时版本的 `reason=frame_limit frames=1000` 收尾（12,408,000 B），同会话 `walk_diag` 记到 1160 行才随退出关闭（15 s 上限内）——两者计数与关闭条件独立。

**X 键 constant/gear 的实测限制**：Joy 模块经 SDL2 读取物理手柄，服务器无输入设备访问权限（`/dev/uinput` 仅 root、robot 不在 input 组、sudo 需密码），无法在服务器上伪造手柄事件；X 键路径代码与 50 Hz 分支完全相同（merge 未改动），需在真机（用户操作）完成 constant/gear 两模式与 X 退出确认。

## 9. 已知边界

- 四模型为单实例切换（同一时间只加载一个模型）；四组配置并列保留，整块注释切换。
- r13 候选权重来自中断任务 171，sidecar 事后重建；导出日志与本表已注明。
- 训练侧辨识参数（armature/摩擦/纯延迟）不上真机；真机使用实际反馈与指令时序。
- 离线回放的反馈为脚本化关节跟随，用于管线/增益/时序验证，不评价行走质量。
- 服务器 glibc 2.31 与预编译 ruckig 的兼容处理仅作用于离线回放脚本，不影响部署产物。
