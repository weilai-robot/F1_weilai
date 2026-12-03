#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""F1 真机腰部 pitch/roll 真实机械限位 & 上身 IMU 骨盆反算验证脚本。

默认行为：锁住除 lumbar_pitch / lumbar_roll 外的全部 27 个关节（双腿、双臂、lumbar_yaw 均锁死不动），
仅释放 lumbar_pitch 与 lumbar_roll 为零力矩，方便手掰实测机械硬限位！

用法（在 build 目录下，机器人安全吊架悬空）：
  终端 1：bash run_main.sh --cfg ./cfg/x1_cfg_lumbar_test.yaml
  终端 2：source ros2_source.sh && python3 test_lumbar_limits.py

可选参数：
  --hold zero  （默认）先发 /zero_mode 平滑回零 2.5s，再切 /lumbar_pr_free_zero（其他 27 关节锁在零位，仅腰 pitch/roll 自由）
  --hold keep  不回零，直接切 /lumbar_pr_free_keep（其他 27 关节锁在当前姿态，仅腰 pitch/roll 自由）
  --hold idle  全机 29 关节零力矩（兼容普通 x1_cfg.yaml）
"""

from __future__ import annotations

import argparse
import datetime
import json
import math
import os
import select
import signal
import sys
import termios
import time
import tty
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float32

RAD2DEG = 180.0 / math.pi

LUMBAR_JOINTS = ("lumbar_pitch_joint", "lumbar_roll_joint", "lumbar_yaw_joint")
LUMBAR_ACTUATORS = ("lumbar_left_actuator", "lumbar_right_actuator", "lumbar_yaw_actuator")

URDF_LIMITS = {
    "lumbar_pitch_joint": (-0.15, 0.45),
    "lumbar_roll_joint": (-0.25, 0.25),
    "lumbar_yaw_joint": (-1.00, 1.00),
}
DANCE_RANGE = {
    "lumbar_pitch_joint": (-0.108, 0.440),
    "lumbar_roll_joint": (-0.240, 0.240),
    "lumbar_yaw_joint": (0.003, 0.990),
}

MODE_TOPICS = (
    "/idle_mode",
    "/keep_mode",
    "/zero_mode",
    "/lumbar_pr_free_keep",
    "/lumbar_pr_free_zero",
)


# ---- 与 C++ party_mimic_motion.cc 完全一致的四元数与上身->骨盆反算 ----

def quat_normalize(q: Tuple[float, float, float, float]) -> Tuple[float, float, float, float]:
    n = math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3])
    if not math.isfinite(n) or n < 1e-12:
        return (1.0, 0.0, 0.0, 0.0)
    return (q[0] / n, q[1] / n, q[2] / n, q[3] / n)


def quat_to_mat(q: Tuple[float, float, float, float]) -> List[List[float]]:
    w, x, y, z = quat_normalize(q)
    return [
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
        [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
        [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
    ]


def mat_mul(a: List[List[float]], b: List[List[float]]) -> List[List[float]]:
    return [
        [sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)]
        for i in range(3)
    ]


def mat_transpose(a: List[List[float]]) -> List[List[float]]:
    return [[a[j][i] for j in range(3)] for i in range(3)]


def mat_to_rpy_deg(r: List[List[float]]) -> Tuple[float, float, float]:
    roll = math.atan2(r[2][1], r[2][2])
    pitch = math.asin(max(-1.0, min(1.0, -r[2][0])))
    yaw = math.atan2(r[1][0], r[0][0])
    return (roll * RAD2DEG, pitch * RAD2DEG, yaw * RAD2DEG)


def compensate_torso_to_pelvis_mat(
    q_torso_wxyz: Tuple[float, float, float, float],
    q_yaw: float,
    q_roll: float,
    q_pitch: float,
) -> Tuple[List[List[float]], List[List[float]]]:
    cz, sz = math.cos(q_yaw), math.sin(q_yaw)
    cx, sx = math.cos(-q_roll), math.sin(-q_roll)
    cy, sy = math.cos(q_pitch), math.sin(q_pitch)
    rz = [[cz, -sz, 0.0], [sz, cz, 0.0], [0.0, 0.0, 1.0]]
    rx = [[1.0, 0.0, 0.0], [0.0, cx, -sx], [0.0, sx, cx]]
    ry = [[cy, 0.0, sy], [0.0, 1.0, 0.0], [-sy, 0.0, cy]]
    r_bt = mat_mul(mat_mul(rz, rx), ry)
    r_torso = quat_to_mat(q_torso_wxyz)
    r_pelvis = mat_mul(r_torso, mat_transpose(r_bt))
    return r_torso, r_pelvis


def wrap_deg(d: float) -> float:
    return (d + 180.0) % 360.0 - 180.0


@dataclass
class EnvelopeTracker:
    pitch_bin_rad: float = 0.05
    jmin: Dict[str, float] = field(default_factory=dict)
    jmax: Dict[str, float] = field(default_factory=dict)
    amin: Dict[str, float] = field(default_factory=dict)
    amax: Dict[str, float] = field(default_factory=dict)
    pitch_roll_bins: Dict[int, List[float]] = field(default_factory=dict)
    marks: List[Dict[str, object]] = field(default_factory=list)
    pelvis_ref_rpy_deg: Optional[Tuple[float, float, float]] = None
    pelvis_max_drift_deg: List[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    sample_count: int = 0

    def reset(self) -> None:
        self.jmin.clear()
        self.jmax.clear()
        self.amin.clear()
        self.amax.clear()
        self.pitch_roll_bins.clear()
        self.marks.clear()
        self.pelvis_ref_rpy_deg = None
        self.pelvis_max_drift_deg = [0.0, 0.0, 0.0]
        self.sample_count = 0

    def reset_imu_ref(self) -> None:
        self.pelvis_ref_rpy_deg = None
        self.pelvis_max_drift_deg = [0.0, 0.0, 0.0]

    def update(
        self,
        joint_pos: Dict[str, float],
        actr_pos: Dict[str, float],
        pelvis_rpy_deg: Optional[Tuple[float, float, float]],
    ) -> None:
        if not all(k in joint_pos for k in LUMBAR_JOINTS):
            return
        self.sample_count += 1
        for k in LUMBAR_JOINTS:
            v = joint_pos[k]
            if k not in self.jmin or v < self.jmin[k]:
                self.jmin[k] = v
            if k not in self.jmax or v > self.jmax[k]:
                self.jmax[k] = v

        for k in LUMBAR_ACTUATORS:
            if k in actr_pos:
                v = actr_pos[k]
                if k not in self.amin or v < self.amin[k]:
                    self.amin[k] = v
                if k not in self.amax or v > self.amax[k]:
                    self.amax[k] = v

        p = joint_pos["lumbar_pitch_joint"]
        r = joint_pos["lumbar_roll_joint"]
        b = int(round(p / self.pitch_bin_rad))
        if b not in self.pitch_roll_bins:
            self.pitch_roll_bins[b] = [r, r, 1]
        else:
            entry = self.pitch_roll_bins[b]
            if r < entry[0]:
                entry[0] = r
            if r > entry[1]:
                entry[1] = r
            entry[2] += 1

        if pelvis_rpy_deg is not None:
            if self.pelvis_ref_rpy_deg is None:
                self.pelvis_ref_rpy_deg = pelvis_rpy_deg
            else:
                for i in range(3):
                    drift = abs(wrap_deg(pelvis_rpy_deg[i] - self.pelvis_ref_rpy_deg[i]))
                    if drift > self.pelvis_max_drift_deg[i]:
                        self.pelvis_max_drift_deg[i] = drift


class LumbarLimitNode(Node):
    def __init__(self) -> None:
        super().__init__("f1_lumbar_limit_tester")
        self.pubs: Dict[str, object] = {
            topic: self.create_publisher(Float32, topic, 10) for topic in MODE_TOPICS
        }
        self.joint_pos: Dict[str, float] = {}
        self.actr_pos: Dict[str, float] = {}
        self.actr_eff: Dict[str, float] = {}
        self.imu_quat: Optional[Tuple[float, float, float, float]] = None
        self.imu_valid: bool = False

        self.create_subscription(JointState, "/joint_states", self._on_joint_states, 10)
        self.create_subscription(JointState, "/actuator_states", self._on_actuator_states, 10)
        self.create_subscription(Imu, "/imu/data", self._on_imu, 10)

    def _on_joint_states(self, msg: JointState) -> None:
        for i, name in enumerate(msg.name):
            if i < len(msg.position):
                self.joint_pos[name] = float(msg.position[i])

    def _on_actuator_states(self, msg: JointState) -> None:
        for i, name in enumerate(msg.name):
            if i < len(msg.position):
                self.actr_pos[name] = float(msg.position[i])
            if i < len(msg.effort):
                self.actr_eff[name] = float(msg.effort[i])

    def _on_imu(self, msg: Imu) -> None:
        q = (
            float(msg.orientation.w),
            float(msg.orientation.x),
            float(msg.orientation.y),
            float(msg.orientation.z),
        )
        n = math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3])
        if math.isfinite(n) and n > 0.5:
            self.imu_quat = (q[0] / n, q[1] / n, q[2] / n, q[3] / n)
            self.imu_valid = True

    def trigger(self, topic: str) -> None:
        msg = Float32()
        msg.data = 1.0
        pub = self.pubs[topic]
        for _ in range(3):
            pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.02)
            time.sleep(0.02)

    def spin_wait(self, seconds: float) -> None:
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_for_feedback(self, timeout_s: float = 5.0) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if all(k in self.joint_pos for k in LUMBAR_JOINTS):
                return True
        return False

    def get_imu_rpy(
        self,
    ) -> Tuple[Optional[Tuple[float, float, float]], Optional[Tuple[float, float, float]]]:
        if not self.imu_valid or self.imu_quat is None:
            return None, None
        if not all(k in self.joint_pos for k in LUMBAR_JOINTS):
            return None, None
        r_t, r_p = compensate_torso_to_pelvis_mat(
            self.imu_quat,
            self.joint_pos["lumbar_yaw_joint"],
            self.joint_pos["lumbar_roll_joint"],
            self.joint_pos["lumbar_pitch_joint"],
        )
        return mat_to_rpy_deg(r_t), mat_to_rpy_deg(r_p)


def format_dashboard(node: LumbarLimitNode, tr: EnvelopeTracker, state_label: str) -> str:
    torso_rpy, pelvis_rpy = node.get_imu_rpy()
    lines = [
        "\033[2J\033[H" + "=" * 88,
        f"  F1 腰部 pitch/roll 真实机械限位测量  |  当前模式: {state_label}",
        "  按键: [r]清极值 [z]重置IMU零点 [m]打点 [k]全锁keep [u]释放腰PR [0]回零 [i]全idle [q]退出",
        "=" * 88,
        f"  采样帧数: {tr.sample_count}   (其余 27 关节锁定不动，仅手掰腰部 pitch / roll 至各向硬限位)",
        "",
        "  关节                  当前(rad / deg)      实测[min, max](rad)       URDF限位         舞蹈需求      覆盖?",
        "  " + "-" * 84,
    ]
    for jn in LUMBAR_JOINTS:
        cur = node.joint_pos.get(jn, float("nan"))
        lo = tr.jmin.get(jn, cur)
        hi = tr.jmax.get(jn, cur)
        u_lo, u_hi = URDF_LIMITS[jn]
        d_lo, d_hi = DANCE_RANGE[jn]
        ok = (lo <= d_lo + 1e-3) and (hi >= d_hi - 1e-3)
        tag = "✓ 已覆盖" if ok else ("  已锁定" if jn == "lumbar_yaw_joint" else "  未测满")
        lines.append(
            f"  {jn:20s} {cur:+7.4f} ({cur*RAD2DEG:+6.1f}°)  "
            f"[{lo:+7.4f}, {hi:+7.4f}]  "
            f"[{u_lo:+5.2f},{u_hi:+5.2f}]  "
            f"[{d_lo:+6.3f},{d_hi:+6.3f}]  {tag}"
        )

    lines.append("")
    lines.append("  腰部执行器原始状态:")
    for an in LUMBAR_ACTUATORS:
        ap = node.actr_pos.get(an)
        ae = node.actr_eff.get(an)
        if ap is None:
            lines.append(f"    {an:24s}: N/A")
        else:
            alo = tr.amin.get(an, ap)
            ahi = tr.amax.get(an, ap)
            eff_s = f"{ae:+6.2f} Nm" if ae is not None else "N/A"
            lines.append(
                f"    {an:24s}: raw_pos={ap:+7.4f} rad [{alo:+7.4f}, {ahi:+7.4f}] | eff={eff_s}"
            )

    lines.append("")
    lines.append("  2D 组合极限 (按 pitch 每 0.05 rad 分档 -> 实测 roll 范围):")
    if tr.pitch_roll_bins:
        for b in sorted(tr.pitch_roll_bins.keys()):
            rmin, rmax, cnt = tr.pitch_roll_bins[b]
            p_center = b * tr.pitch_bin_rad
            lines.append(
                f"    pitch ≈ {p_center:+5.2f} rad ({p_center*RAD2DEG:+5.1f}°) : "
                f"roll ∈ [{rmin:+7.4f}, {rmax:+7.4f}] rad "
                f"([{rmin*RAD2DEG:+5.1f}°, {rmax*RAD2DEG:+5.1f}°])  (n={int(cnt)})"
            )
    else:
        lines.append("    (暂无样本)")

    lines.append("")
    lines.append("  上身 body DCU IMU → 骨盆系反算核对 (吊架固定骨盆掰腰时，反算骨盆应基本不动):")
    if torso_rpy is not None and pelvis_rpy is not None:
        lines.append(
            f"    原始上身 IMU rpy : ({torso_rpy[0]:+6.2f}°, {torso_rpy[1]:+6.2f}°, {torso_rpy[2]:+6.2f}°)"
        )
        lines.append(
            f"    反算骨盆系 rpy   : ({pelvis_rpy[0]:+6.2f}°, {pelvis_rpy[1]:+6.2f}°, {pelvis_rpy[2]:+6.2f}°)  "
            f"| 最大漂移: ({tr.pelvis_max_drift_deg[0]:.2f}°, {tr.pelvis_max_drift_deg[1]:.2f}°, {tr.pelvis_max_drift_deg[2]:.2f}°)"
        )
    else:
        lines.append("    /imu/data 未就绪或全零")

    if tr.marks:
        lines.append("")
        lines.append(f"  已打点标记 ({len(tr.marks)} 条，最新): {tr.marks[-1]}")
    return "\n".join(lines)


def save_and_print_summary(tr: EnvelopeTracker, out_dir: str) -> None:
    print("\n" + "=" * 88)
    print("  F1 腰部真实限位测量汇总报告")
    print("=" * 88)
    if tr.sample_count == 0:
        print("  未采集到任何有效样本。")
        return

    summary = {
        "timestamp": datetime.datetime.now().isoformat(),
        "samples": tr.sample_count,
        "joints": {},
        "actuators": {},
        "pitch_roll_2d_bins": [],
        "pelvis_imu_max_drift_deg": [round(x, 3) for x in tr.pelvis_max_drift_deg],
        "marks": tr.marks,
    }

    for jn in LUMBAR_JOINTS:
        lo, hi = tr.jmin[jn], tr.jmax[jn]
        d_lo, d_hi = DANCE_RANGE[jn]
        u_lo, u_hi = URDF_LIMITS[jn]
        covers_dance = (lo <= d_lo) and (hi >= d_hi)
        summary["joints"][jn] = {
            "measured_min_rad": round(lo, 5),
            "measured_max_rad": round(hi, 5),
            "measured_min_deg": round(lo * RAD2DEG, 2),
            "measured_max_deg": round(hi * RAD2DEG, 2),
            "urdf_range_rad": [u_lo, u_hi],
            "dance_range_rad": [d_lo, d_hi],
            "covers_dance": covers_dance,
        }
        status = "满足舞蹈需求" if covers_dance else "⚠ 小于舞蹈需求（或该轴处于锁定态）"
        print(
            f"  {jn:20s}: 实测 [{lo:+.4f}, {hi:+.4f}] rad "
            f"([{lo*RAD2DEG:+.1f}°, {hi*RAD2DEG:+.1f}°]) | 舞蹈 [{d_lo:+.3f}, {d_hi:+.3f}] | {status}"
        )

    for an in LUMBAR_ACTUATORS:
        if an in tr.amin:
            summary["actuators"][an] = {
                "raw_min_rad": round(tr.amin[an], 5),
                "raw_max_rad": round(tr.amax[an], 5),
            }
            print(f"  {an:20s}: raw [{tr.amin[an]:+.4f}, {tr.amax[an]:+.4f}] rad")

    print("\n  [2D 组合极限 (pitch -> roll)]")
    for b in sorted(tr.pitch_roll_bins.keys()):
        rmin, rmax, cnt = tr.pitch_roll_bins[b]
        pc = round(b * tr.pitch_bin_rad, 3)
        summary["pitch_roll_2d_bins"].append(
            {"pitch_bin_rad": pc, "roll_min_rad": round(rmin, 5), "roll_max_rad": round(rmax, 5), "count": int(cnt)}
        )
        print(f"    pitch ≈ {pc:+.2f} rad : roll ∈ [{rmin:+.4f}, {rmax:+.4f}] rad (n={int(cnt)})")

    print(
        f"\n  [body DCU IMU 骨盆反算最大漂移] roll={tr.pelvis_max_drift_deg[0]:.2f}°, "
        f"pitch={tr.pelvis_max_drift_deg[1]:.2f}°, yaw={tr.pelvis_max_drift_deg[2]:.2f}°"
    )

    p_lo, p_hi = tr.jmin["lumbar_pitch_joint"], tr.jmax["lumbar_pitch_joint"]
    r_lo, r_hi = tr.jmin["lumbar_roll_joint"], tr.jmax["lumbar_roll_joint"]
    margin = 0.02
    print("\n  [建议写入 rl_x1.yaml 的腰部实测保护阈值 (留 0.02 rad 余量)]")
    print(f"    lumbar_pitch_limit: [{p_lo + margin:+.3f}, {p_hi - margin:+.3f}]  # 实测硬限位 [{p_lo:+.4f}, {p_hi:+.4f}]")
    print(f"    lumbar_roll_limit : [{r_lo + margin:+.3f}, {r_hi - margin:+.3f}]  # 实测硬限位 [{r_lo:+.4f}, {r_hi:+.4f}]")

    try:
        os.makedirs(out_dir, exist_ok=True)
        fname = f"lumbar_limits_{datetime.datetime.now().strftime('%Y%m%d_%H%M%S')}.json"
        fpath = os.path.join(out_dir, fname)
        with open(fpath, "w", encoding="utf-8") as f:
            json.dump(summary, f, ensure_ascii=False, indent=2)
        print(f"\n  已保存测量报告: {fpath}")
    except OSError as exc:
        print(f"\n  [WARN] 保存 JSON 失败: {exc}")


def main() -> int:
    parser = argparse.ArgumentParser(description="F1 吊架腰部 pitch/roll 真实机械限位测试（其他 27 关节锁定不动）")
    parser.add_argument(
        "--hold",
        choices=("zero", "keep", "idle"),
        default="zero",
        help="zero=其他27关节锁在零位仅释放腰pitch/roll(默认); keep=其他27关节锁在当前姿态仅释放腰pitch/roll; idle=全机零力矩",
    )
    parser.add_argument("--out-dir", type=str, default="./log", help="测量报告 JSON 输出目录 (默认 ./log)")
    args = parser.parse_args()

    rclpy.init()
    node = LumbarLimitNode()
    try:
        print("=" * 88)
        print("  F1 腰部 pitch/roll 真实机械限位测量脚本")
        print("  请确认机器人已吊架悬空，且终端 1 已运行: bash run_main.sh --cfg ./cfg/x1_cfg_lumbar_test.yaml")
        print("=" * 88)
        print("\n等待 /joint_states 反馈...")
        if not node.wait_for_feedback(timeout_s=5.0):
            print("[ERROR] 5 秒内未收到腰部 /joint_states，请确认 aimrt_main 已启动且已 source ros2_source.sh")
            return 1
        print(f"已连接 /joint_states（共 {len(node.joint_pos)} 个关节）。")

        if args.hold == "zero":
            input("\n按 [Enter] 先平滑回零 (/zero_mode)，再仅释放腰部 pitch/roll（其他 27 关节锁死在零位）...")
            print("-> 发送 /zero_mode，等待 2.5s 平滑回零...")
            node.trigger("/zero_mode")
            node.spin_wait(2.5)
            print("-> 发送 /lumbar_pr_free_zero（请手扶上身，仅释放腰部 pitch & roll 为零力矩）...")
            node.trigger("/lumbar_pr_free_zero")
            node.spin_wait(0.3)
            unlock_topic = "/lumbar_pr_free_zero"
            state_label = "其他27关节锁零位 + 腰PR自由"
        elif args.hold == "keep":
            input("\n按 [Enter] 锁住其他 27 关节在当前姿态，仅释放腰部 pitch/roll（请先扶稳上身）...")
            print("-> 发送 /lumbar_pr_free_keep ...")
            node.trigger("/lumbar_pr_free_keep")
            node.spin_wait(0.3)
            unlock_topic = "/lumbar_pr_free_keep"
            state_label = "其他27关节锁当前位 + 腰PR自由"
        else:
            print("-> 发送 /idle_mode（全机 29 关节零力矩）...")
            node.trigger("/idle_mode")
            node.spin_wait(0.3)
            unlock_topic = "/idle_mode"
            state_label = "全机29关节零力矩(idle)"

        tr = EnvelopeTracker()
        stop = False

        def _on_sigint(_s, _f) -> None:
            nonlocal stop
            stop = True

        signal.signal(signal.SIGINT, _on_sigint)

        fd = sys.stdin.fileno()
        is_tty = sys.stdin.isatty()
        old_settings = termios.tcgetattr(fd) if is_tty else None
        try:
            if is_tty:
                tty.setcbreak(fd)
            last_draw = 0.0
            while not stop:
                rclpy.spin_once(node, timeout_sec=0.02)
                _, pelvis_rpy = node.get_imu_rpy()
                tr.update(node.joint_pos, node.actr_pos, pelvis_rpy)

                if is_tty and select.select([sys.stdin], [], [], 0.0)[0]:
                    ch = sys.stdin.read(1).lower()
                    if ch == "q":
                        break
                    elif ch == "r":
                        tr.reset()
                    elif ch == "z":
                        tr.reset_imu_ref()
                    elif ch == "k":
                        node.trigger("/keep_mode")
                        state_label = "全机29关节锁定(keep)"
                    elif ch == "u":
                        node.trigger(unlock_topic)
                        state_label = (
                            "其他27关节锁零位 + 腰PR自由"
                            if unlock_topic == "/lumbar_pr_free_zero"
                            else ("其他27关节锁当前位 + 腰PR自由" if unlock_topic == "/lumbar_pr_free_keep" else "全机idle")
                        )
                    elif ch == "0":
                        node.trigger("/zero_mode")
                        state_label = "全机回零(zero)"
                    elif ch == "i":
                        node.trigger("/idle_mode")
                        state_label = "全机零力矩(idle)"
                    elif ch == "m":
                        tr.marks.append(
                            {
                                "t": round(time.monotonic(), 3),
                                "pitch": round(node.joint_pos.get("lumbar_pitch_joint", 0.0), 4),
                                "roll": round(node.joint_pos.get("lumbar_roll_joint", 0.0), 4),
                                "yaw": round(node.joint_pos.get("lumbar_yaw_joint", 0.0), 4),
                                "actr_L": round(node.actr_pos.get("lumbar_left_actuator", 0.0), 4),
                                "actr_R": round(node.actr_pos.get("lumbar_right_actuator", 0.0), 4),
                            }
                        )

                now = time.monotonic()
                if now - last_draw >= 0.07:
                    sys.stdout.write(format_dashboard(node, tr, state_label) + "\n")
                    sys.stdout.flush()
                    last_draw = now
        finally:
            if old_settings is not None:
                termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)

        if args.hold != "idle":
            print("\n-> 退出前切换 /keep_mode 锁定当前姿态，防止松手后上身晃动...")
            node.trigger("/keep_mode")
            node.spin_wait(0.2)
        save_and_print_summary(tr, args.out_dir)
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
