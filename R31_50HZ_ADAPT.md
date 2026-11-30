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
| 训练 PD | `rl_walk_leg.stiffness → [65,88,100,81,40,100]`、`damping → [6.5,6.5,13,6.5,1.5,5.5]`（左右各一遍；来自 `F1Stage1NoFilter50HzCfg.control` ← `stage1_50hz_no_filter.json` kp/kd）。A8116 `kd_max=5`，髋 yaw Kd=13 会在驱动侧被裁到 5。 |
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