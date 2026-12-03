#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""F1 真机腰部真实机械限位 & 上身 IMU 骨盆反算验证脚本。

提供两种安全模式（均请先将机器人安全吊架悬空）：

1. manual 模式（默认，最安全，无需重编、直接配合 `bash run_main.sh`）：
   - 终端 1（build 目录）：bash run_main.sh
   - 终端 2（build 目录）：source ros2_source.sh && python3 test_lumbar_limits.py
   - 脚本自动发 /idle_mode 确保全机零力矩，操作员用手将腰部缓慢推至各方向物理硬限位：
       * 纯后仰 (pitch_min)、纯前弯 (pitch_max)
       * 纯右倾 (roll_min)、纯左倾 (roll_max)
       * 纯右转 (yaw_min)、纯左转 (yaw_max)
       * 组合角极限（如前弯 +0.40 rad 时左右侧倾极限）
   - 终端实时显示关节角、历史 [min, max] 包络、按 pitch 分桶的 2D (pitch, roll) 可达范围、
     电机原始反馈，以及上身 body DCU IMU 反算骨盆姿态的稳定性验证。

2. active 模式（可选，低刚度电驱小步试探 + 堵转力矩自动刹车）：
   - 终端 1（build 目录）：./aimrt_main --cfg_file_path=./cfg/x1_cfg_lumbar_test.yaml
     （仅启动 DcuDriverModule，不加载 ControlModule，避免 /joint_cmd 双发冲突）
   - 终端 2（build 目录）：source ros2_source.sh && source ./install/share/ros2_plugin_proto/local_setup.bash
                          python3 test_lumbar_limits.py --mode active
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

# 对照基准：URDF 标称限位 & dance1_subject3_255_706 实际需求范围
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
    # bin_idx -> [roll_min, roll_max, count]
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
    def __init__(self, active_mode: bool = False) -> None:
        super().__init__("f1_lumbar_limit_tester")
        self.idle_pub = self.create_publisher(Float32, "/idle_mode", 10)
        self.joint_cmd_pub = None
        self._JointCommand = None
        if active_mode:
            from my_ros2_proto.msg import JointCommand  # type: ignore

            self._JointCommand = JointCommand
            self.joint_cmd_pub = self.create_publisher(JointCommand, "/joint_cmd", 10)

        self.joint_order: List[str] = []
        self.joint_pos: Dict[str, float] = {}
        self.joint_vel: Dict[str, float] = {}
        self.actr_pos: Dict[str, float] = {}
        self.actr_eff: Dict[str, float] = {}
        self.imu_quat: Optional[Tuple[float, float, float, float]] = None
        self.imu_valid: bool = False
        self.last_js_time: float = 0.0

        self.create_subscription(JointState, "/joint_states", self._on_joint_states, 10)
        self.create_subscription(JointState, "/actuator_states", self._on_actuator_states, 10)
        self.create_subscription(Imu, "/imu/data", self._on_imu, 10)

    def _on_joint_states(self, msg: JointState) -> None:
        if not self.joint_order and msg.name:
            self.joint_order = list(msg.name)
        for i, name in enumerate(msg.name):
            if i < len(msg.position):
                self.joint_pos[name] = float(msg.position[i])
            if i < len(msg.velocity):
                self.joint_vel[name] = float(msg.velocity[i])
        self.last_js_time = time.monotonic()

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

    def send_idle(self) -> None:
        msg = Float32()
        msg.data = 1.0
        for _ in range(3):
            self.idle_pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.02)
            time.sleep(0.02)

    def publish_lumbar_cmd(
        self,
        target_pitch: float,
        target_roll: float,
        target_yaw: float,
        kp: float,
        kd: float,
        zero_all: bool = False,
    ) -> None:
        if self.joint_cmd_pub is None or self._JointCommand is None or not self.joint_order:
            return
        cmd = self._JointCommand()
        cmd.name = list(self.joint_order)
        n = len(cmd.name)
        cmd.position = [0.0] * n
        cmd.velocity = [0.0] * n
        cmd.effort = [0.0] * n
        cmd.stiffness = [0.0] * n
        cmd.damping = [0.0] * n
        if not zero_all:
            targets = {
                "lumbar_pitch_joint": target_pitch,
                "lumbar_roll_joint": target_roll,
                "lumbar_yaw_joint": target_yaw,
            }
            for i, jn in enumerate(cmd.name):
                if jn in targets:
                    cmd.position[i] = targets[jn]
                    cmd.stiffness[i] = kp
                    cmd.damping[i] = kd
                else:
                    # 非腰部关节给极小柔顺阻尼或零力矩，不锁死
                    cmd.position[i] = self.joint_pos.get(jn, 0.0)
                    cmd.stiffness[i] = 0.0
                    cmd.damping[i] = 0.0
        self.joint_cmd_pub.publish(cmd)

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


def format_dashboard(node: LumbarLimitNode, tr: EnvelopeTracker) -> str:
    torso_rpy, pelvis_rpy = node.get_imu_rpy()
    lines = [
        "\033[2J\033[H" + "=" * 86,
        "  F1 腰部真实机械限位测量仪表盘 [MANUAL 零力矩手动模式]",
        "  按键: [r] 清零极值  [z] 重置IMU零点  [m] 打点标记  [q / Ctrl+C] 退出并出报告",
        "=" * 86,
        f"  采样帧数: {tr.sample_count}   (请用手将腰部缓慢掰至各向硬限位及前弯+侧倾组合极限)",
        "",
        "  关节                  当前(rad / deg)      实测[min, max](rad)       URDF限位         舞蹈需求      覆盖?",
        "  " + "-" * 82,
    ]
    for jn in LUMBAR_JOINTS:
        cur = node.joint_pos.get(jn, float("nan"))
        lo = tr.jmin.get(jn, cur)
        hi = tr.jmax.get(jn, cur)
        u_lo, u_hi = URDF_LIMITS[jn]
        d_lo, d_hi = DANCE_RANGE[jn]
        ok = (lo <= d_lo + 1e-3) and (hi >= d_hi - 1e-3)
        tag = "✓ 已覆盖" if ok else "  未测满"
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
    lines.append("  上身 body DCU IMU → 骨盆系反算实时核对 (吊架固定骨盆掰腰时，反算骨盆应基本不动):")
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
    print("\n" + "=" * 86)
    print("  F1 腰部真实限位测量汇总报告")
    print("=" * 86)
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
        status = "满足舞蹈需求" if covers_dance else "⚠ 小于舞蹈需求（需检查是否推满或裁剪轨迹）"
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


def run_manual_mode(node: LumbarLimitNode, args: argparse.Namespace) -> int:
    if not args.no_idle:
        print("-> 发送 /idle_mode 确保全机零力矩...")
        node.send_idle()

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
                sys.stdout.write(format_dashboard(node, tr) + "\n")
                sys.stdout.flush()
                last_draw = now
    finally:
        if old_settings is not None:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)

    save_and_print_summary(tr, args.out_dir)
    return 0


def run_active_mode(node: LumbarLimitNode, args: argparse.Namespace) -> int:
    print("=" * 86)
    print("  F1 腰部真实限位 [ACTIVE 低刚度电驱步进模式]")
    print("  前提：终端 1 必须仅运行 DcuDriverModule (./aimrt_main --cfg_file_path=./cfg/x1_cfg_lumbar_test.yaml)")
    print(f"  参数：kp={args.kp}, kd={args.kd}, step={args.step} rad, 堵转力矩阈值={args.max_eff} Nm, 跟踪误差阈值={args.max_err} rad")
    print("=" * 86)

    tr = EnvelopeTracker()
    cur_p = node.joint_pos["lumbar_pitch_joint"]
    cur_r = node.joint_pos["lumbar_roll_joint"]
    cur_y = node.joint_pos["lumbar_yaw_joint"]
    cmd_p, cmd_r, cmd_y = cur_p, cur_r, cur_y
    enabled = True

    def ramp_to(dst_p: float, dst_r: float, dst_y: float) -> bool:
        nonlocal cmd_p, cmd_r, cmd_y
        max_delta = max(abs(dst_p - cmd_p), abs(dst_r - cmd_r), abs(dst_y - cmd_y))
        duration = max(0.3, max_delta / max(args.speed, 0.02))
        steps = max(1, int(duration * 100))
        sp, sr, sy = cmd_p, cmd_r, cmd_y
        for i in range(1, steps + 1):
            frac = i / float(steps)
            tp = sp + (dst_p - sp) * frac
            tr_ = sr + (dst_r - sr) * frac
            ty = sy + (dst_y - sy) * frac
            node.publish_lumbar_cmd(tp, tr_, ty, args.kp, args.kd, zero_all=False)
            rclpy.spin_once(node, timeout_sec=0.01)
            _, pelvis_rpy = node.get_imu_rpy()
            tr.update(node.joint_pos, node.actr_pos, pelvis_rpy)

            # 堵转 / 触碰硬限位自动刹车
            eff_l = abs(node.actr_eff.get("lumbar_left_actuator", 0.0))
            eff_r = abs(node.actr_eff.get("lumbar_right_actuator", 0.0))
            eff_y = abs(node.actr_eff.get("lumbar_yaw_actuator", 0.0))
            ep = abs(node.joint_pos["lumbar_pitch_joint"] - tp)
            er = abs(node.joint_pos["lumbar_roll_joint"] - tr_)
            ey = abs(node.joint_pos["lumbar_yaw_joint"] - ty)
            if max(eff_l, eff_r, eff_y) > args.max_eff or max(ep, er, ey) > args.max_err:
                # 立刻回退目标到当前实际位置，避免憋力
                cmd_p = node.joint_pos["lumbar_pitch_joint"]
                cmd_r = node.joint_pos["lumbar_roll_joint"]
                cmd_y = node.joint_pos["lumbar_yaw_joint"]
                node.publish_lumbar_cmd(cmd_p, cmd_r, cmd_y, args.kp, args.kd, zero_all=False)
                print(
                    f"  [!] 自动停步（疑似触碰限位）: actual=({cmd_p:+.4f}, {cmd_r:+.4f}, {cmd_y:+.4f}) "
                    f"| eff=(L:{eff_l:.1f}, R:{eff_r:.1f}, Y:{eff_y:.1f} Nm) | err=({ep:.3f}, {er:.3f}, {ey:.3f})"
                )
                return False
            time.sleep(0.01)
        cmd_p, cmd_r, cmd_y = dst_p, dst_r, dst_y
        return True

    try:
        while True:
            rclpy.spin_once(node, timeout_sec=0.02)
            ap = node.joint_pos["lumbar_pitch_joint"]
            ar = node.joint_pos["lumbar_roll_joint"]
            ay = node.joint_pos["lumbar_yaw_joint"]
            el = node.actr_eff.get("lumbar_left_actuator", 0.0)
            er = node.actr_eff.get("lumbar_right_actuator", 0.0)
            ey = node.actr_eff.get("lumbar_yaw_actuator", 0.0)
            print(
                f"\n当前: pitch={ap:+.4f}({ap*RAD2DEG:+5.1f}°) roll={ar:+.4f}({ar*RAD2DEG:+5.1f}°) "
                f"yaw={ay:+.4f}({ay*RAD2DEG:+5.1f}°) | eff=(L:{el:+.1f}, R:{er:+.1f}, Y:{ey:+.1f} Nm)"
            )
            raw = input("指令 [p+/p-/r+/r-/y+/y- | p <val> | r <val> | y <val> | 0=回零 | f=零力矩 | q=退出]: ").strip().lower()
            if raw in ("q", "quit", "exit"):
                break
            elif raw == "f":
                enabled = False
                node.publish_lumbar_cmd(0.0, 0.0, 0.0, 0.0, 0.0, zero_all=True)
                print("  -> 已切换全机零力矩。")
            elif raw == "0":
                enabled = True
                ramp_to(0.0, 0.0, 0.0)
            elif raw == "p+":
                enabled = True
                ramp_to(cmd_p + args.step, cmd_r, cmd_y)
            elif raw == "p-":
                enabled = True
                ramp_to(cmd_p - args.step, cmd_r, cmd_y)
            elif raw == "r+":
                enabled = True
                ramp_to(cmd_p, cmd_r + args.step, cmd_y)
            elif raw == "r-":
                enabled = True
                ramp_to(cmd_p, cmd_r - args.step, cmd_y)
            elif raw == "y+":
                enabled = True
                ramp_to(cmd_p, cmd_r, cmd_y + args.step)
            elif raw == "y-":
                enabled = True
                ramp_to(cmd_p, cmd_r, cmd_y - args.step)
            elif raw.startswith(("p ", "r ", "y ")):
                try:
                    axis, val_s = raw.split()
                    val = float(val_s)
                    enabled = True
                    if axis == "p":
                        ramp_to(val, cmd_r, cmd_y)
                    elif axis == "r":
                        ramp_to(cmd_p, val, cmd_y)
                    elif axis == "y":
                        ramp_to(cmd_p, cmd_r, val)
                except ValueError:
                    print("  格式错误，示例: p 0.30")
            else:
                if enabled:
                    node.publish_lumbar_cmd(cmd_p, cmd_r, cmd_y, args.kp, args.kd, zero_all=False)
    except KeyboardInterrupt:
        print("\n[!] 收到 Ctrl+C，立即切零力矩退出...")
    finally:
        for _ in range(5):
            node.publish_lumbar_cmd(0.0, 0.0, 0.0, 0.0, 0.0, zero_all=True)
            time.sleep(0.01)
        save_and_print_summary(tr, args.out_dir)
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="F1 腰部真实机械限位 & 上身 IMU 骨盆反算测试")
    parser.add_argument(
        "--mode",
        choices=("manual", "active"),
        default="manual",
        help="manual=零力矩手推测限位(默认, 配合 run_main.sh); active=低刚度电驱步进(配合 x1_cfg_lumbar_test.yaml)",
    )
    parser.add_argument("--no-idle", action="store_true", help="manual 模式启动时不主动发送 /idle_mode")
    parser.add_argument("--kp", type=float, default=40.0, help="active 模式腰部刚度 (默认 40)")
    parser.add_argument("--kd", type=float, default=4.0, help="active 模式腰部阻尼 (默认 4)")
    parser.add_argument("--step", type=float, default=0.02, help="active 模式单步增量 rad (默认 0.02)")
    parser.add_argument("--speed", type=float, default=0.15, help="active 模式斜坡速度 rad/s (默认 0.15)")
    parser.add_argument("--max-eff", type=float, default=25.0, help="active 模式电机堵转停步阈值 Nm (默认 25)")
    parser.add_argument("--max-err", type=float, default=0.05, help="active 模式跟踪误差停步阈值 rad (默认 0.05)")
    parser.add_argument("--out-dir", type=str, default="./log", help="测量报告 JSON 输出目录 (默认 ./log)")
    args = parser.parse_args()

    rclpy.init()
    node = LumbarLimitNode(active_mode=(args.mode == "active"))
    try:
        print("等待 /joint_states 反馈...")
        if not node.wait_for_feedback(timeout_s=5.0):
            print("[ERROR] 5 秒内未收到腰部 /joint_states，请确认 aimrt_main 已启动且已 source ros2_source.sh")
            return 1
        print(f"已连接 /joint_states（共 {len(node.joint_pos)} 个关节）。")
        if args.mode == "manual":
            return run_manual_mode(node, args)
        return run_active_mode(node, args)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
