# r31 50 Hz rl_walk_leg 适配记录（F1_X1method_50hz）

目标模型：`TASK_20261130_134` `model_5000.pt`（r31 = r20_4000 + r21 w60→w30 + 前置 r27 衰减）。
权重 SHA-256：`a59eac980d64c9afb17b871702b55dfe15b5670de340713f4ebd4bc4f91647f7`。

## 已完成

| 项 | 结果 |
|---|---|
| ONNX 导出 | `src/module/control_module/policy/rl_walk_leg_r31_50hz.onnx`，输入 `float32[1,3102]`、输出 `float32[1,12]`，`ActorCriticF1Equivariant.act_inference()` 整体入图（含镜像观测+镜像动作还原取平均） |
| ONNX SHA-256 | `db112999420e54dc27ba71e6d34e25604e32dcd6096053c93ce893aafcccef98` |
| ONNX vs PyTorch | 本机 ONNX Runtime 1.23.2，32 组随机输入（含零历史）**max abs err = 1.43e-6**（静态 batch=1） |
| 策略周期 | `rl_walk_leg.walk_step_conf.decimation 10 → 20`（1000Hz 底下每 20ms 推理一次 = 50 Hz） |
| 默认站姿 | `rl_walk_leg.init_state → [-0.28649936, 0, 0, 0.49, -0.20350064, 0]`（左右同值，取自 `robot_contract.json`） |
| 训练 PD | `rl_walk_leg.stiffness → [65,88,100,81,40,100]`、`damping → [6.5,6.5,13,6.5,1.5,5.5]`（左右各一遍；来自 `F1Stage1NoFilter50HzCfg.control` ← `stage1_50hz_no_filter.json` kp/kd）。原 A8116 `kd_max=5` 会把髋 yaw Kd=13 裁到 5；**合入 main(`9b20ca6`) 后 `kd_max` 0~5→0~20，Kd=13 生效不再被裁**（真机侧固件需匹配 0–20 编码）。 |
| 观测布局 | 47 维顺序/缩放与训练一致（lin_vel 2 / ang_vel 1 / dof_pos 1 / dof_vel 0.05 / quat 1）；66 帧=3102 与 ONNX 输入一致 |
| 历史/上一动作 | 仅在 `r31_mode: true` 时：进入/重入 `last_actions_.setZero()` + `propri_history_buffer_.setZero()`，只追加一帧（与训练 `f1_env.py:561-565` 一致）；旧策略(如 `rl_walk_leg_shoulder`，`r31_mode` 缺省 false)仍走原"填满历史"逻辑。 |
| 相位 | 仅 `r31_mode: true` 时按策略步累计 `phase_time_ += 0.001*decimation`（20ms/步）/ 0.7s 周期，站立清零；旧策略沿用墙钟相位。控制器每配置独立实例，不串到 `rl_walk_leg_shoulder`。 |
| 重入首周期 | `RestartController()` 置 `force_infer_`；`Update()` 首拍强制观测初始化+推理并把 `loop_count_=0` 作为新节拍起点，之后在 `decimation` 整数倍推理（**0/20/40…**，间隔=20 个底层周期），避免重入先用旧动作、也修正了旧版差一拍。 |
| 切换线程安全 | 触发器**回调线程只提交请求**（`pending_events_` + `pending_switch_`，1s 节流），**状态机切换 + 控制器复位在控制线程同周期完成**，随后 `Update` 走首帧强制推理再发布命令；避免回调与控制循环对 `state_machine_`/`force_infer_`/`phase_time_` 的数据竞争。 |
| 滤波开关/参数 | `lpf_conf.enabled:false`（缺字段默认 true 保旧行为）。`enabled=true` 时用 YAML 的 `wc`、`ts` 构造滤波器（`emplace_back(wc, ts)`，原为硬编码 100/0.001）；`enabled=false` 串联直通位置、并联踝直通力矩。 |

## 待验收（服务器/真机）

- 部署端 ORT **1.19.2** 对 PyTorch 复验：**已完成**，16 组固定输入 **max abs err = 4.768e-07**（服务器 F1 env python onnxruntime 1.19.2）。
- 服务器 C++ 构建：**已完成**（BUILD_RC=0）。环境与可复现命令（服务器 `tare-codex`，沙箱 `~/F1_train/yanni/f1-deploy-r31`）：
  - ROS2 = conda env `/home/robot/Anaconda/envs/F1/ros_humble`（rclcpp 16.0.18）；设置 `AMENT_PREFIX_PATH`、`CMAKE_PREFIX_PATH`、`LD_LIBRARY_PATH`、`PKG_CONFIG_PATH` 指向该 env（**必须设 AMENT_PREFIX_PATH**，否则 rosidl_typesupport_c 找不到）。
  - AimRT 由 CMake FetchContent 拉 **v1.7.0**（GitHub 经代理可达；归档里的 aimrt 缓存是旧版，缺 `add_protobuf_gencode_target_for_proto_path`，不可复用）。
  - 额外编译参数：`-DCMAKE_POLICY_VERSION_MINIMUM=3.5 -DPython3_EXECUTABLE=$R/bin/python3 -DCMAKE_CXX_FLAGS_RELEASE="-O3 -DNDEBUG -Wno-error=pedantic"`（liburing 的 C 头在全局 `-Werror -pedantic` 下报匿名结构体，用该追加降级）。
  - 产物：`libxyber_x1_infer_control_module.a` 含 `control_module.cc`/`rl_controller.cc`；`build/install/bin/aimrt_main`；`build/install/bin/cfg/control_module/policy/rl_walk_leg_r31_50hz.onnx` 与 `rl_x1.yaml` 已 install。
- 逐帧核对 C++ 拼出的 3102 观测（关节顺序、指令符号、历史首帧=零+一帧）：可用已打通构建做离线核对（`XYBER_X1_INFER_SIMULATION=ON` 运行时回放）。
- 验证 1000Hz×decimation20 → 每 20ms 推理一次；起步、停后再走、退出后重入（重入首周期已强制先推理）。
- 同一输入对照 `lpf_conf.enabled` 两种状态：分别记录串联关节目标位置、并联踝目标力矩。
## 服务器离线回放结果（已完成，SIMULATION=OFF + ControlModule-only 回放 cfg）
- 启动：`cfg/replay_r31.yaml`（仅 ControlModule，ros2 订阅 `[local,ros2]`），`aimrt_main` 正常，ControlModule Init/Start succeeded。
- 触发 zero(0.2s)→stand(1.4s)→walk_leg(2.6s)（回调有 1s 节流，故触发间隔 >1s）；采 `/joint_cmd` 14558 行。
- **推理节拍 = 0.020s**（50Hz，decimation 20）实测确认。
- **stand→walk 左髋 pitch 跳变**：t≈2.7004(+0.1244) → 2.7103(**−0.2347**)，单步 **Δ≈−0.359 rad**；stiffness 300(pd_stand) → 65(r31 Kp)。→ 交接处需插值过渡。
- 并联踝力矩路径：walk 时 left_ankle_pitch position/stiffness=0、**effort≈27 N·m**（filter off=直通计算力矩）。
- 训练 PD 已生效（walk 髋 pitch Kp=65）。
- 待补：`lpf_conf.enabled` true/false 两路对照（当前测的是 false）。
- 真机：关节方向、实际控制周期、站姿切换、滤波效果。

## 站立→行走交接过渡（已实现 + 服务器回放验收）

实现（串/并联分开，按 `.oma`/omma 指导）：
- 配置：`rl_walk_leg.transition_conf.duration_s: 0.3`（缺省/0 关闭，旧行为不变）。
- 捕获：`ControlModule::MainLoop` 在切换拍**先快照上一拍实际发布的 `cmd_msg`**（此时仍是站立命令），再复位控制器并 `SetTransitionStartCommand(prev_cmd, freq_)`。仅 RL 控制器（r31）实现，PD 为空实现。
- 混合：`RLController::GetJointCmdData`（1kHz）按 `s=cycle/total` 线性过渡，策略内部观测不变（仍用 r31 默认角）：
  - **串联髋/膝**：position/Kp/Kd 从上一拍下发线性过渡到 r31 输出。s=0 首拍 = 上一拍命令（精确连续）。
  - **并联踝**：增益衰减期 `position` **保持上一拍站立目标不动**（驱动对 position 做逆解，插向占位 0 会额外改变电机位置目标，见 `ankle_transmission.cc:198`）；Kp/Kd 线性降到 0；同时 effort 0→r31 力矩；Kp 归零后 position 才切到 0、进入纯力矩。
- 改动文件：`control_module.cc`、`rl_controller.{h,cc}`、`controller_base.h`、`cfg/rl_x1.yaml`（未 commit）。

回放验收（`tare-codex` 沙箱，`ROS_DOMAIN_ID=42` 隔离，不终止其它 feeder）：
- **交接跳变消除**：左髋 pitch 末站立 `0.122998` → 首走 `0.119921`，**Δ=−0.0031**（原基线 −0.3591，≈117× 缩小）；Kp 300→296.9→…→65、Kd 5→5.02→…→6.5 逐拍线性。
- **并联踝**：左踝 pitch position 全程保持 −0.207394（站立值不动），Kp 300→1、Kd 5→0.017 线性衰减，effort 0→−0.035→…→25.7 渐进；Kp=0 那一拍 position 才由 −0.207→0，effort 接管为 27.2 N·m（Kp=0 时 position 改变不产生力矩）。
- **坐标修正（提交前修复）**：过渡起点取自已发布 `cmd_msg`，其 position 已加过 `joint_offset`；改为在 `ControlModule` 保存过渡起点时**先减回控制器坐标**，发布处统一加一次。腿偏置全 0 时不可见。用 `left/right_hip_pitch` 临时置 `joint_offset=0.1` 验证：交接仍连续 `Δ=−0.0081 rad`（若无修复会双加偏置产生 ≈+0.1 跳变）。
- 过渡窗内 per-sample 残留 ~0.05 rad 摆动 = **r31 开环步态输出**（harness 全程恒喂 r31 默认 `joint_states`，见上"固定观测"），并非交接项；该项需闭环/站立反馈回放判定。

滤波 A/B（`ROS_DOMAIN_ID=43`，同 harness，均带 0.3s 过渡）：
- 开滤波后串联位置的小幅高频抖动减小、并联踝 effort 过零更连续（off: −0.586→+0.049 跳变；on: −0.660→−0.411→−0.084→+0.313），与 wc=100 rad/s(≈15.9 Hz)、1kHz 运算、20ms 台阶被抹平一致。
- **局限**：两次独立回放因开环相位漂移（步数不同）非同一输入，只能做定性/统计对比；精确传递函数对照需确定性/闭环输入。

环境补充：直接起 `aimrt_main` 时 **`LD_LIBRARY_PATH` 必须含 `/home/robot/Anaconda/envs/F1/ros_humble/lib`**（否则 `librclcpp.so` 加载失败、插件起不来）；并行回放用独立 `ROS_DOMAIN_ID` 即可与其它 feeder 隔离，无需 kill。

## 合入 main（9b20ca6 硬件基线）+ 新站姿 A→X 复验

- 合并 `origin/main`（`9b20ca6`）入 `F1_X1method_50hz`：merge commit `ecc0b2d`，**无冲突**（仅 `rl_x1.yaml` 文件级重叠，且我的 `rl_walk_leg.transition_conf` 与上游 `pd_stand.init_state` 分处不同块）。
- 站姿按上游更新：`pd_stand.init_state` 左右腿同值 **`[-0.28, 0, 0, 0.45, -0.17]`**（hip_pitch/roll/yaw/knee/ankle_pitch）；**r31（X）走自己的训练默认角** `[-0.2865,0,0,0.49,-0.2035,0]` 不变。
- 一并带入的上机相关上游改动：`dcu_x1.yaml` 左髋 pitch 传动方向 −1→1、左右膝 direction 对调；`common_type.h` A8116/A4315 `kd_max` 0~5→**0~20**（真机侧固件需匹配）；Encos PDO/ID 解复用、腰部 2-DOF 并联传动。
- A→X 复验（domain 46，新站姿 + 0.3s 过渡，滤波关）：
  - A 站立收敛到新姿：hip_pitch −0.2826、hip_roll/yaw 0、knee 0.4660、ankle_pitch −0.1834（knee/ankle 仍处 ramp，向 0.45/−0.17 逼近）。
  - A→X **相邻采样指令差**（双腿全关节复算）：hip_pitch +0.001436、hip_roll **±0.009511**、hip_yaw ±0.002211、knee −0.003494、ankle_pitch/roll 0（并联踝位置保持）。**最大位置差 = 0.009511 rad（髋 roll）**；新站姿更接近 r31 默认，gap 比旧站姿更小。
  - 本轮验收对象是**控制器下发命令**；切换前膝/踝仍在向站立目标过渡，站稳后反馈与实际电机响应留待真机验收。