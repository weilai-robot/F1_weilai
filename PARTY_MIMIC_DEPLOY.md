# PartyMimic 29-DOF 舞蹈真机部署说明（`party_mimic_dance` 分支）

基于 `main`（`f0ed163`，含实机电机方向修正、Encos `kd_max=20`、腰部 2-DOF 并联正逆运动学、`body` DCU IMU 链路与 RT 门禁），接入 PartyMimic 29-DOF 全身跟踪部署图（deploy ONNX），支持 F1 真机舞蹈部署。

## 1. 部署资产（自 `party_mimic_F/deliver/deploy_kit/f1_dance_v6b_s0/` 同步）

| 文件 | 路径 | 说明 |
|---|---|---|
| 部署 ONNX | `src/module/control_module/policy/party_mimic/f1_dance_v6b_s0_last_deploy.onnx` | 36.5 MB，IR v8 / opset 17（兼容本仓 ORT 1.19.2），输入 `proprio [930]` / `root_quat_hist [80]` / `ref_joint_pos [348]` / `ref_root [84]` → `action [29]` |
| 默认参考轨迹 | `src/module/control_module/policy/party_mimic/reference/dance1_subject3_255_706.npz` | 750 帧 @ 50 Hz（15.0 s），CPU MuJoCo A1–A5 全过（body 8.7 mm） |
| 校验基准 | `src/module/control_module/policy/party_mimic/f1_dance_v6b_s0_last_deploy.check.npz` | 单拍输入与 torch 期望输出（本机 ORT 复验 max err `1.91e-6`） |
| 上游部署配置 | `src/module/control_module/policy/party_mimic/f1_dance_v6b_s0_last_deploy.yaml` | 与 `rl_x1.yaml` `pm_dance` 的 29 关节顺序 / `q0` / `kp` / `kd` / `action_scale` 逐项一致 |

切换其他 50 Hz 参考片段或策略（如 `f1_all_s0`、`f1_all_e6b_s0` 或未来 H=20 模型）时，只需替换 `rl_x1.yaml` 中 `pm_dance.onnx_conf.policy_file` 与 `motion_file`（`H` / `K` 自动从 ONNX 输入形状解析，`.npz` 支持未压缩及 zlib 压缩格式，并按 `joint_names` 自动校验/重排关节列）。

## 2. 首帧对齐与真机关键适配

1. **航向角（Yaw）首帧对齐（`align_conf.align_yaw: True`）**
   - `dance1_subject3_255_706.npz` 第 0 帧根姿态为 `rpy = (+0.2°, +14.2°, -93.1°)`，而真机站立朝向任意。
   - 切入 `pm_dance` 首帧时计算纯绕 Z 轴偏置 `q_yaw_align = YawQuat(yaw(ref_rq[0]) - yaw(q_imu0))`，之后每拍 `q_robot_motion = q_yaw_align * q_imu_pelvis`。
   - **纯 Z 轴对齐保证**：首帧航向误差严格为 0，且重力投影 `g_b = -R[2, :]` 严格不受偏置影响（避免错误旋转重力向量）。不对齐时在反朝向（如 `yaw=90°`）会在第 61 帧跌倒；对齐后任意初始朝向轨迹一致。
2. **策略闭环平滑引入（`align_conf.lead_in_seconds: 2.0`，100 帧 @ 50 Hz）**
   - 参考第 0 帧本身为大幅起舞姿态（与 `pd_stand` 最大差 `1.65 rad`、`lumbar_pitch = +0.44 rad`、`body_pitch = +14.2°`）：
     - 若用开环 PD 强行插值到第 0 帧，真机在地面无闭环平衡会直接倾倒（MuJoCo 实测倾倒）；
     - 若直接从 `pd_stand` 跳入参考第 0 帧，首帧关节指令阶跃高达 `1.84 rad`。
   - 本实现动态在参考轨迹前拼接 `2.0 s` 余弦缓动引入段，从当前实测关节角 `q_cur` 与航向对齐后的当前根姿态 `q_robot_motion(0)` 平滑过渡至参考第 0 帧：
     - 有效第 0 帧满足 `q_ref[0] == q_cur` 且 `R_robot^T R_ref == I`（零初始误差）；
     - 全程由 RL 策略闭环保持平衡，前 5 拍最大指令跳变由 `1.84 rad` 降至 `0.073 rad`。
3. **控制模式入口交接（`step_conf.handover_duration_s: 0.2`）**
   - `ControlModule::MainLoop()` 在控制线程内原子完成状态切换、`RestartController()` 与 `SetTransitionStartCommand(prev_cmd)`，消除 ROS2 回调与控制线程的数据竞争。
   - 前 `200 ms` 内将串联关节的 `(pos, kp, kd)` 与并联踝关节的 `(kp/kd → 0, effort → tau_des)` 从 `pd_stand` 末拍命令平滑交接至 `pm_dance`（并联踝在 `kp > 0` 期间保持 `prev_pos` 有效，防止 `AnkleParallelTransmission` IK 越界）。
   - `/imu/data` 改为与 `/joint_states` 一致地广播至所有控制器，确保从 `stand` 切入 `pm_dance` 的第 0 个 1 ms 周期即拥有最新有效 IMU。
4. **真机上身 IMU → 骨盆系运动学补偿（`imu_conf.imu_frame: torso`）**
   - 真机 `dcu_x1.yaml` 使用 `body` DCU（上身躯干 `lumbar_pitch_link`），而 PartyMimic 训练 IMU 位于骨盆 `base_link`。舞蹈中腰部大角度运动（`lumbar_yaw` 至 `0.99 rad`、`lumbar_pitch` 至 `0.44 rad`），若不补偿 MuJoCo 第 58 帧即跌倒。
   - `CompensateTorsoImuToPelvis()` 按 F1 腰部链 `R_bt = R_z(q_yaw) * R_x(-q_roll) * R_y(+q_pitch)` 实时反算骨盆姿态与角速度（与骨盆原生 IMU 跟踪精度一致：`0.0312 rad`）。仿真配置 `rl_x1_sim.yaml` 设为 `imu_frame: pelvis`；若真机后续换装骨盆独立 IMU，仅需改 YAML 为 `pelvis`。
5. **腰部并联实测限位、IK 安全钳位与连续 10 次触限零力矩保护**
   - 实机吊架测得腰部真实物理硬限位：`lumbar_pitch ∈ [-0.2519, +0.8087] rad`、`lumbar_roll ∈ [-0.3430, +0.3173] rad`（均宽于 URDF 标称与舞蹈需求）。
   - 指令侧 `joint_pos_min/max` 将腰部钳位在实测留足安全余量的 `[-0.16, +0.65] / [-0.28, +0.28]`（四角最大 IK `|arg| ≈ 0.95 < 1.0`，永不触发 `LumbarParallelTransmission` IK 越界保护停机，且完整保留舞蹈前弯时的重力补偿 PD 提前量）。
   - 反馈侧 `lumbar_safety_conf` 监测实测 `lumbar_pitch` / `lumbar_roll`：一旦连续 `10` 次到达 `[-0.16, +0.65]` / `[-0.28, +0.28]`（默认 1000 Hz = 10 ms，可通过 `check_at_policy_rate: True` 切换 50 Hz = 200 ms），即打印 `AIMRT_ERROR` 并锁存全机 29 关节清零下力矩（`kp=0, kd=0, effort=0`）；切回 `idle` / `keep` / `stand` 后自动解除。
   - 尾部默认 `return_to_stand_seconds: 2.0` + `tail_hold_frames: 12`（`>= K+2`，规避部署图末 11 帧速度语义差异），舞蹈结束后平滑回直立站姿并闭环保持，便于切回 `/stand_mode`。
   - 运行期内置 IMU 有效性门禁（未收到有效四元数拒绝启动并保持原命令）与倾角保护（`max_tilt_rad: 0.85` ≈ 48.7°，触发后切被动阻尼）。

## 3. 编译与真机操作流程

### 3.1 编译（目标 Linux 实时机 / 服务器）
```bash
bash build.sh
# 若环境报 liburing pedantic 错，参考 F1_X1method_50hz 附加:
# bash build.sh -DCMAKE_CXX_FLAGS_RELEASE="-O3 -DNDEBUG -Wno-error=pedantic"
```
编译后 ONNX 与参考 `.npz` 会自动安装到 `build/cfg/control_module/policy/party_mimic/` 与 `build/install/bin/cfg/control_module/policy/party_mimic/`。

### 3.2 真机启动与触发（务必先吊架悬空验证！）
1. 进入 `build` 部署目录并先做 preflight 自检：
   ```bash
   cd build
   bash run_main.sh --check-only
   ```
   确认 `[7] ONNX 模型就位` 检出 `cfg/control_module/policy/party_mimic/f1_dance_v6b_s0_last_deploy.onnx`。
2. 正式启动：
   ```bash
   bash run_main.sh
   ```
3. 手柄按键流程（`joy_x1.yaml`）：
   - `B`（`/zero_mode`）→ `A`（`/stand_mode`）站稳
   - 按 `Y`（`/dance_mode`）进入 `party_mimic_dance`（或终端执行 `ros2 topic pub --once /dance_mode std_msgs/msg/Float32 "{data: 1.0}"`）
   - 约 2 s 平滑引入 → 15 s 舞蹈 → 2 s 平滑回站姿保持
   - 任意时刻可按 `A` 切回 `/stand_mode`、`Back` 切 `/keep_mode`、`Start` 急停 `/idle_mode`

### 3.3 吊架首测核对项与自动诊断 CSV（`pm_diag`）
- 核对日志首行 `[PartyMimic] Aligned frame 0: delta_yaw=... deg, max|q_ref0-q_cur|=... rad` 正常打印、无 IMU 报错。
- 每次切入 `party_mimic_dance` 会自动在后台线程记录 50 Hz 诊断 CSV（默认路径 `build/log/pm_diag_YYYYMMDD_HHMMSS_s<N>.csv`，单次最长 `30 s`，切回 `stand`/`idle`/`keep` 自动刷盘关闭；RT 控制线程仅写无锁 SPSC 环形缓冲，零堆分配/零磁盘 I/O）。
- CSV 包含：原始上身 IMU 姿态/RPY/角速度/加速度（`raw_imu_*`）、腰部反算后的骨盆姿态/RPY/角速度（`pelvis_*`）、航向对齐后的 motion 系姿态与重力投影（`motion_q*`, `g_b*`）、参考根姿态与相对姿态误差（`ref_*`, `rel_*`），以及全部 29 关节的 `q`, `qd`, `ref_q`, `act`, `pos_des`, `pub_pos`, `pub_eff`, `pub_kp`, `pub_kd`。
- 若需对 IMU 假设做免重编 A/B 排查，可在 `rl_x1.yaml` 的 `pm_dance.imu_conf` 中直接调节：
  - `auto_level_from_accel: True`（默认开启）：切入舞蹈前在 `pd_stand` 静止阶段缓存加速度计重力方向，首帧左乘世界系调平四元数，自动消除上电 `ApplyDcuImuOffset()` 带来的世界系倾角零偏（同时严格保持机体角速度与腰部反算不变）；启动日志会打印 `World auto-level from accel: tilt=... deg`；
  - `mount_rpy_deg: [roll, pitch, yaw]`：可选静态机体安装偏置补偿；
  - `compensate_gyro: False/True`：开关腰部相对角速度扣减。

## 4. 本地验证记录（2026-12-02）

| 验证项 | 结果 |
|---|---|
| C++17 核心编译（`party_mimic_motion.cc`，`-Wall -Wextra -Werror -pedantic`，含/不含 zlib） | 0 warning / 0 error |
| C++ `.npz` 加载（无压缩 + `savez_compressed`）及 `joint_names` 逆序重排 | 通过（750×29，50 Hz） |
| C++ `PartyMimicRuntime` vs Python `f1_deploy_inputs.py`（5 步连续对比 + ONNX 推理） | `proprio` `2.98e-8`、`root_quat_hist`/`ref_joint_pos`/`ref_root` `0.00e+0`、`action` `1.91e-6` |
| `check.npz` ORT 冒烟测试 | max abs err `1.91e-6` |
| `rl_x1.yaml` / `rl_x1_sim.yaml` 参数一致性 + `cfg_helper.py onnx-models` | 与上游 `deploy.yaml` 逐项一致（`<1e-12`） |
| CPU MuJoCo 全链路闭环（`torso_imu` 补偿 + `yaw` `0°/90°/-135°` + `2s` 引入 + `0.2s` 交接 + 腰限位 + `2s` 回站 + `3s` 保持） | 3/3 朝向全程 1100 帧不倒，首 5 拍最大跳变 `0.073 rad`，舞蹈关节平均误差 `0.0312 rad`，终态高度 `0.581 m` / 倾角 `1.3°` |
