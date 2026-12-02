#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""F1 吊架悬空关节方向与腰部并联机构交互测试脚本。

使用前提：
  1. 机器人已安全吊架悬空，双腿、脚掌与腰部活动空间无遮挡；
  2. 终端 1 在 build 目录启动测试配置：
       bash run_main.sh --cfg ./cfg/x1_cfg_dir_test.yaml
  3. 终端 2 在 build 目录执行本脚本：
       source ros2_source.sh
       python3 test_joint_directions.py

可选参数：
  --only <name1,name2>   仅执行指定测试项（如 --only lumbar_pitch,lumbar_roll）
  --settle <sec>         每步切换后等待稳定时间，默认 2.6 s（PD 插值 2.0 s）
"""

import argparse
import signal
import sys
import time
from dataclasses import dataclass
from typing import Dict, List, Optional

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32


@dataclass
class TestCase:
    key: str
    title: str
    topic: str
    targets: Dict[str, float]
    watch_actuators: List[str]
    expected_motion: str
    reversed_fix: str
    notes: str = ""


TEST_CASES: List[TestCase] = [
    TestCase(
        key="hip_roll_left",
        title="1/9 左髋 Roll (left_hip_roll_joint = +0.15 rad / +8.6°)",
        topic="/test/hip_roll_left",
        targets={"left_hip_roll_joint": 0.15},
        watch_actuators=["left_hip_roll_actuator"],
        expected_motion="左腿向【外侧（机器人左侧 +Y）】打开（右腿不动）",
        reversed_fix="dcu_x1.yaml -> left_hip_roll_trans.direction 取反 (-1.0 -> 1.0)",
        notes="F1 URDF hip_roll 轴向(+X)与旧 X1(-X)相反，本项高概率需要翻号。",
    ),
    TestCase(
        key="hip_roll_right",
        title="2/9 右髋 Roll (right_hip_roll_joint = -0.15 rad / -8.6°)",
        topic="/test/hip_roll_right",
        targets={"right_hip_roll_joint": -0.15},
        watch_actuators=["right_hip_roll_actuator"],
        expected_motion="右腿向【外侧（机器人右侧 -Y）】打开（左腿不动）",
        reversed_fix="dcu_x1.yaml -> right_hip_roll_trans.direction 取反 (-1.0 -> 1.0)",
        notes="指令给负值测试外展，避免与左腿碰撞。",
    ),
    TestCase(
        key="hip_yaw_left",
        title="3/9 左髋 Yaw (left_hip_yaw_joint = +0.15 rad / +8.6°)",
        topic="/test/hip_yaw_left",
        targets={"left_hip_yaw_joint": 0.15},
        watch_actuators=["left_hip_yaw_actuator"],
        expected_motion="左脚尖向【左侧（外八，俯视逆时针）】旋转",
        reversed_fix="dcu_x1.yaml -> left_hip_yaw_trans.direction 取反 (-1.0 -> 1.0)",
    ),
    TestCase(
        key="hip_yaw_right",
        title="4/9 右髋 Yaw (right_hip_yaw_joint = -0.15 rad / -8.6°)",
        topic="/test/hip_yaw_right",
        targets={"right_hip_yaw_joint": -0.15},
        watch_actuators=["right_hip_yaw_actuator"],
        expected_motion="右脚尖向【右侧（外八，俯视顺时针）】旋转",
        reversed_fix="dcu_x1.yaml -> right_hip_yaw_trans.direction 取反 (-1.0 -> 1.0)",
    ),
    TestCase(
        key="ankle_roll_left",
        title="5/9 左踝 Roll (left_ankle_roll_joint = +0.10 rad / +5.7°)",
        topic="/test/ankle_roll_left",
        targets={"left_ankle_pitch_joint": 0.0, "left_ankle_roll_joint": 0.10},
        watch_actuators=["left_ankle_right_actuator", "left_ankle_left_actuator"],
        expected_motion="从机器人【背后向前看】，左脚掌【左边抬高、右边压低】（左脚外翻），无明显绷脚/勾脚",
        reversed_fix="核对左脚 5号(上长杆)/6号(下短杆) motor_id 绑定是否互换（勿盲目统一改 direction）",
    ),
    TestCase(
        key="ankle_roll_right",
        title="6/9 右踝 Roll (right_ankle_roll_joint = +0.10 rad / +5.7°)",
        topic="/test/ankle_roll_right",
        targets={"right_ankle_pitch_joint": 0.0, "right_ankle_roll_joint": 0.10},
        watch_actuators=["right_ankle_left_actuator", "right_ankle_right_actuator"],
        expected_motion="从机器人【背后向前看】，右脚掌【左边抬高、右边压低】（右脚内翻），无明显绷脚/勾脚",
        reversed_fix="核对右脚 5号(上长杆)/6号(下短杆) motor_id 绑定是否互换（勿盲目统一改 direction）",
    ),
    TestCase(
        key="lumbar_pitch",
        title="7/9 腰部并联 Pitch (lumbar_pitch = +0.15 rad / +8.6°, roll = 0)",
        topic="/test/lumbar_pitch",
        targets={"lumbar_pitch_joint": 0.15, "lumbar_roll_joint": 0.0},
        watch_actuators=["lumbar_left_actuator", "lumbar_right_actuator"],
        expected_motion="上身相对骨盆【纯向前弯腰（前倾约 8.6°）】，左右两侧连杆同步下推、无左右歪斜",
        reversed_fix=(
            "若【纯向后仰】：dcu_x1.yaml lumbar_parallel_trans 的 direction_left 与 direction_right 同时取反；\n"
            "          若【明显绕X轴左右歪且憋力】：说明左右曲柄一升一降，仅把 direction_left 取反 (-1.0 -> 1.0)"
        ),
        notes="重点观察两台腰电机 raw 角度应大小相近、符号相反（镜像安装），且无侧倾。",
    ),
    TestCase(
        key="lumbar_roll",
        title="8/9 腰部并联 Roll (lumbar_roll = +0.15 rad / +8.6°, pitch = 0)",
        topic="/test/lumbar_roll",
        targets={"lumbar_pitch_joint": 0.0, "lumbar_roll_joint": 0.15},
        watch_actuators=["lumbar_left_actuator", "lumbar_right_actuator"],
        expected_motion="上身相对骨盆【纯向机器人左侧倾倒（约 8.6°，绕 -X 轴）】，无明显前后弯腰",
        reversed_fix=(
            "若【纯向右倾】：检查 lumbar_left_actuator / lumbar_right_actuator 是否 can_id 1/2 对调；\n"
            "          若【反而前后弯腰】：说明左右方向同号了，需仅反转其中一侧 direction"
        ),
        notes="F1/X1 URDF 中 lumbar_roll 轴向为 [-1, 0, 0]，正值向左倾。",
    ),
    TestCase(
        key="lumbar_yaw",
        title="9/9 腰部 Yaw (lumbar_yaw_joint = +0.15 rad / +8.6°)",
        topic="/test/lumbar_yaw",
        targets={"lumbar_yaw_joint": 0.15},
        watch_actuators=["lumbar_yaw_actuator"],
        expected_motion="上身相对骨盆向【左转（俯视逆时针，绕 +Z 轴）】",
        reversed_fix="dcu_x1.yaml -> lumbar_yaw_trans.direction 取反 (1.0 -> -1.0)",
    ),
]


class DirectionTester(Node):
    def __init__(self) -> None:
        super().__init__("f1_direction_tester")
        self.pubs: Dict[str, object] = {}
        for topic in ["/idle_mode", "/keep_mode", "/zero_mode"] + [tc.topic for tc in TEST_CASES]:
            self.pubs[topic] = self.create_publisher(Float32, topic, 10)

        self.joint_pos: Dict[str, float] = {}
        self.actr_pos: Dict[str, float] = {}
        self.actr_eff: Dict[str, float] = {}
        self.last_js_time: float = 0.0
        self.last_as_time: float = 0.0

        self.create_subscription(JointState, "/joint_states", self._on_joint_states, 10)
        self.create_subscription(JointState, "/actuator_states", self._on_actuator_states, 10)

    def _on_joint_states(self, msg: JointState) -> None:
        for name, pos in zip(msg.name, msg.position):
            self.joint_pos[name] = pos
        self.last_js_time = time.monotonic()

    def _on_actuator_states(self, msg: JointState) -> None:
        for i, name in enumerate(msg.name):
            if i < len(msg.position):
                self.actr_pos[name] = msg.position[i]
            if i < len(msg.effort):
                self.actr_eff[name] = msg.effort[i]
        self.last_as_time = time.monotonic()

    def spin_wait(self, seconds: float) -> None:
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)

    def trigger(self, topic: str) -> None:
        msg = Float32()
        msg.data = 1.0
        for _ in range(3):
            self.pubs[topic].publish(msg)
            rclpy.spin_once(self, timeout_sec=0.02)
            time.sleep(0.03)

    def wait_for_feedback(self, timeout_s: float = 5.0) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.joint_pos:
                return True
        return False

    def print_snapshot(self, tc: TestCase) -> None:
        print("  [实时状态反馈]")
        for jname, target in tc.targets.items():
            val = self.joint_pos.get(jname)
            if val is None:
                print(f"    joint    {jname:26s}: target={target:+.3f} rad | actual=N/A")
            else:
                err = val - target
                print(
                    f"    joint    {jname:26s}: target={target:+.3f} rad | actual={val:+.4f} rad | err={err:+.4f}"
                )
        for aname in tc.watch_actuators:
            pos = self.actr_pos.get(aname)
            eff = self.actr_eff.get(aname)
            if pos is None:
                print(f"    actuator {aname:26s}: N/A")
            else:
                eff_s = f"{eff:+.2f}" if eff is not None else "N/A"
                print(f"    actuator {aname:26s}: raw_pos={pos:+.4f} rad | raw_eff={eff_s}")


def main() -> int:
    parser = argparse.ArgumentParser(description="F1 吊架关节方向与腰部并联交互测试")
    parser.add_argument("--only", type=str, default="", help="仅运行指定项，逗号分隔")
    parser.add_argument("--settle", type=float, default=2.6, help="每步等待稳定秒数 (默认 2.6)")
    args = parser.parse_args()

    selected = TEST_CASES
    if args.only:
        keys = {k.strip() for k in args.only.split(",") if k.strip()}
        selected = [tc for tc in TEST_CASES if tc.key in keys]
        if not selected:
            print(f"未匹配任何测试项，可用项: {[tc.key for tc in TEST_CASES]}")
            return 1

    rclpy.init()
    node = DirectionTester()
    interrupted = False

    def _on_sigint(_sig, _frame) -> None:
        nonlocal interrupted
        interrupted = True
        print("\n[!] 收到 Ctrl+C，立即发送 /zero_mode 回零...")
        node.trigger("/zero_mode")

    signal.signal(signal.SIGINT, _on_sigint)

    print("=" * 72)
    print("  F1 吊架关节方向 & 腰部并联机构验证脚本")
    print("  安全确认：请确保机器人处于吊架悬空状态，且终端1已运行 x1_cfg_dir_test.yaml")
    print("=" * 72)

    print("\n等待 /joint_states 反馈...")
    if not node.wait_for_feedback(timeout_s=5.0):
        print("[ERROR] 5 秒内未收到 /joint_states，请确认 aimrt_main 已启动且已 source ros2_source.sh")
        node.destroy_node()
        rclpy.shutdown()
        return 1
    print(f"已连接 /joint_states（共 {len(node.joint_pos)} 个关节）。")

    input("\n按 [Enter] 先切换至 /zero_mode（所有关节平滑回零），或 Ctrl+C 取消...")
    if interrupted:
        node.destroy_node()
        rclpy.shutdown()
        return 0

    print("-> 发送 /zero_mode，等待 2.5s 稳定...")
    node.trigger("/zero_mode")
    node.spin_wait(2.5)

    results: List[tuple] = []
    try:
        for tc in selected:
            if interrupted:
                break
            print("\n" + "-" * 72)
            print(f"【{tc.title}】")
            print(f"  预期动作: {tc.expected_motion}")
            if tc.notes:
                print(f"  提示    : {tc.notes}")
            cmd = input("  操作 [Enter=执行 | s=跳过 | i=切idle退出 | q=回零退出]: ").strip().lower()
            if cmd == "s":
                results.append((tc, "SKIP", ""))
                continue
            if cmd == "i":
                print("-> 发送 /idle_mode ...")
                node.trigger("/idle_mode")
                break
            if cmd == "q" or interrupted:
                break

            print(f"-> 触发 {tc.topic}，等待 {args.settle:.1f}s 完成 2s 平滑插值...")
            node.trigger(tc.topic)
            node.spin_wait(args.settle)
            node.print_snapshot(tc)

            verdict = input("  实机观察结果 [y=方向一致 | r=方向相反 | a=异常/歪斜/未动]: ").strip().lower()
            note = ""
            if verdict not in ("y", "r", "a"):
                verdict = "u"
            if verdict in ("r", "a"):
                note = input("  简短备注（可选，直接回车跳过）: ").strip()

            print("-> 返回 /zero_mode，等待 2.5s 回零...")
            node.trigger("/zero_mode")
            node.spin_wait(2.5)
            results.append((tc, verdict, note))
    finally:
        print("\n" + "=" * 72)
        print("  测试汇总报告")
        print("=" * 72)
        tag_map = {"y": "PASS (一致)", "r": "REVERSED (反向)", "a": "ABNORMAL (异常)", "SKIP": "SKIP", "u": "UNKNOWN"}
        need_fix: List[tuple] = []
        for tc, v, note in results:
            extra = f" | 备注: {note}" if note else ""
            print(f"  - {tc.key:20s}: {tag_map.get(v, v)}{extra}")
            if v in ("r", "a"):
                need_fix.append((tc, v, note))

        if need_fix:
            print("\n[需要处理的项与修改建议]")
            for tc, v, note in need_fix:
                print(f"  * {tc.key} ({tag_map.get(v, v)}):")
                print(f"      建议: {tc.reversed_fix}")
        else:
            print("\n所有已执行项均通过（或已跳过），无需修改方向。")

        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
