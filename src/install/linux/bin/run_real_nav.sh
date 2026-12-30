#!/bin/bash
# run_real_nav.sh — 大脑导航 + 手柄统一入口（委托 run_main.sh --cfg ./cfg/x1_cfg.yaml）
#
# 与旧版“拆掉 JoyStickModule”方案不同，当前 x1_cfg.yaml 已统一整合手柄与大脑导航：
#   1. 手柄未按 LB 时静默不发零速，不干扰大脑 Nav2 → odom_bridge → /cmd_vel_limiter
#   2. 手柄模式键随时可用（A=stand / Back=keep / Start=idle / Y=super_29 / X=walk）
#   3. 导航期间按住 LB 摇杆立即最高优先级接管，松开 LB 后保持 500ms 缓冲停稳再交回
#   4. 即使不插手柄，JoyStickModule 亦静默运行，不影响纯 ROS2 大脑控制
#
# 大脑侧接口（当前 active_model = super_29 / v4_nav4b_5k）：
#   模式切换 (std_msgs/Float32): /zero_mode → /stand_mode → /walk_mode 或 /super_29_mode（结束先 /stand_mode）
#   速度指令 (geometry_msgs/Twist): /cmd_vel_limiter（vx∈[0.0,0.50] m/s, wz∈[-0.80,0.80] rad/s）
#
# 用法: cd build && bash ./run_real_nav.sh [run_main.sh 参数，如 --check-only]
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}"
exec bash ./run_main.sh --cfg ./cfg/x1_cfg.yaml "$@"
