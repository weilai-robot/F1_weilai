# r31 50 Hz rl_walk_leg 适配记录（F1_X1method_50hz）

目标模型：`TASK_20261130_134` `model_5000.pt`（r31 = r20_4000 + r21 w60→w30）。
权重 SHA-256：`a59eac980d64c9afb17b871702b55dfe15b5670de340713f4ebd4bc4f91647f7`。

## 已完成

| 项 | 结果 |
|---|---|
| ONNX 导出 | `src/module/control_module/policy/rl_walk_leg_r31_50hz.onnx`，输入 `float32[1,3102]`、输出 `float32[1,12]`，`ActorCriticF1Equivariant.act_inference()` 整体入图（含镜像观测+镜像动作还原取平均） |
| ONNX SHA-256 | `db112999420e54dc27ba71e6d34e25604e32dcd6096053c93ce893aafcccef98` |
| ONNX vs PyTorch | 本机 ONNX Runtime 1.23.2，32 组随机输入 **max abs err = 1.43e-6**（静态 batch=1） |
| 策略周期 | `rl_walk_leg.walk_step_conf.decimation 10 → 20`（1000Hz 底下每 20ms 推理一次 = 50 Hz） |
| 默认站姿 | `rl_walk_leg.init_state → [-0.28649936, 0, 0, 0.49, -0.20350064, 0]`（左右腿同值，取自 `robot_contract.json` default_joint_angles） |
| 观测布局 | 47 维顺序/缩放与训练一致：sin/cos、vx/vy/wz、关节位置偏差、关节速度、上一动作、机身角速度、机身欧拉角；`obs_scales` 与 `f1_config.py:363-368` 完全一致（lin_vel 2 / ang_vel 1 / dof_pos 1 / dof_vel 0.05 / quat 1）。历史 66 帧=3102，与 ONNX 输入一致。 |
| 相位 | 改为按策略步累计 `phase_time_ += 0.001*decimation`（20ms/步）/ cycle_time 0.7，站立(cmd_norm≤threshold)清零；`RestartController` 重置 phase_time_。 |
| 滤波开关 | `rl_walk_leg.lpf_conf.enabled: false`（r31 无滤波训练）。代码缺该字段时默认 true 保持旧行为；`enabled=false` 时串联关节直通目标位置、并联踝直通目标力矩。 |

## 待确认 / 阻塞

1. **PD 用哪组（需 owner 决定，未改）**：
   - 训练 env PD（`f1_config.py:139-142`）：Kp [30,40,35,100,35,35]，Kd [3,3,4,8,1.5,1.5]
   - `stage1_50hz_no_filter.json` 顶层 kp/kd：Kp [65,88,100,81,40,100]，Kd [6.5,6.5,13,6.5,1.5,5.5]
   - deploy yaml 现状：Kp [30,40,35,100,35,35]，Kd [3,3,4,10,.5,.5]
   - A8116 `kd_max=5`（`common_type.h:136`）→ 若用 json 那组，髋 yaw Kd=13 必被驱动限幅裁到 5。
2. **构建与行为验收**：需服务器（ROS2/AimRT 依赖）。本机无完整工具链，C++ 改动未编译。待服务器上：
   - `rl_walk_leg_r31_50hz.onnx` 用部署端 ORT **1.19.2** 再跑一次 PyTorch 对齐；
   - 逐帧核对 C++ 拼出的 3102 观测（关节顺序、指令符号、历史首帧）；
   - 20 周期/次推理的耗时与超周期；`stand→walk_leg`、停走再起步、退出再进入的首帧与过渡；
   - 同一输入对照滤波开关两条输出路径（串联位置、并联踝力矩）。
3. 真机关节方向、实际控制周期、站立切换与滤波效果：真机可用后验收。