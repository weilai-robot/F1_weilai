#!/bin/bash
# run_real_nav.sh — 薄 wrapper, 委托 run_main.sh（无手柄导航配置 x1_cfg_real_nav.yaml）
# 与 run.sh（x1_cfg.yaml，手柄）并列：导航期间不加载 JoyStickModule，
# 速度指令唯一来源为 Nav2 → odom_bridge → /cmd_vel_limiter。
# 模式切换须由外部脚本/话题驱动（手柄不可用）: /zero_mode → /stand_mode → /walk_mode
# 用法: bash run_real_nav.sh [run_main.sh 的任意参数，如 --check-only]
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}"
exec bash ./run_main.sh --cfg ./cfg/x1_cfg_real_nav.yaml "$@"