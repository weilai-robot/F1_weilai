"""Offline replay feeder for the F1 100Hz ControlModule.

Runs against `aimrt_main` loaded with only ControlModule (see replay_100hz.yaml).
Publishes /joint_states, /imu/data, /cmd_vel_limiter and mode triggers, captures
/joint_cmd, and writes a CSV plus a small JSON summary.

Timeline (control-module switch callbacks are throttled to 1 s):
  0.2 s zero -> 1.4 s stand -> 2.6 s walk(0.4 m/s) -> 4.2 s stand (exit)
  -> 5.6 s walk(0.4 m/s, re-entry) -> 7.4 s end

Usage: replay_feeder_100hz.py <joint_cmd.csv> <summary.json> [long]
`long` keeps a single continuous walk >10 s (2.6 -> 14.2 s, end 15.0 s) to
verify tm_obs_input .bin stops at 1000 frames while walk_diag keeps recording.
"""
import csv
import json
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from my_ros2_proto.msg import JointCommand
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float32

JOINTS = ["lumbar_yaw_joint", "lumbar_roll_joint", "lumbar_pitch_joint",
          "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
          "left_elbow_pitch_joint", "left_elbow_yaw_joint", "left_wrist_pitch_joint", "left_wrist_roll_joint",
          "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
          "right_elbow_pitch_joint", "right_elbow_yaw_joint", "right_wrist_pitch_joint", "right_wrist_roll_joint",
          "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint", "left_knee_pitch_joint",
          "left_ankle_pitch_joint", "left_ankle_roll_joint",
          "right_hip_pitch_joint", "right_hip_roll_joint", "right_hip_yaw_joint", "right_knee_pitch_joint",
          "right_ankle_pitch_joint", "right_ankle_roll_joint"]
LEG = [-0.28649936, 0.0, 0.0, 0.49, -0.20350064, 0.0]

INIT = {name: 0.0 for name in JOINTS}
for side in ("left", "right"):
    for index, segment in enumerate(("hip_pitch", "hip_roll", "hip_yaw", "knee_pitch", "ankle_pitch", "ankle_roll")):
        INIT[f"{side}_{segment}_joint"] = LEG[index]
for name, value in (("left_shoulder_pitch_joint", 0.15), ("left_shoulder_roll_joint", -0.1),
                    ("left_elbow_pitch_joint", 0.3), ("right_shoulder_pitch_joint", 0.15),
                    ("right_shoulder_roll_joint", -0.1), ("right_elbow_pitch_joint", 0.3)):
    INIT[name] = value

TIMELINE = [  # (time_s, trigger or None, vx)
    (0.2, '/zero_mode', 0.0),
    (1.4, '/stand_mode', 0.0),
    (2.6, '/walk_mode', 0.4),
    (4.2, '/stand_mode', 0.0),
    (5.6, '/walk_mode', 0.4),
]
END_S = 7.4

if len(sys.argv) > 3 and sys.argv[3] == 'long':
    TIMELINE = [  # 单次连续行走 11.6 s（> 10 s 上限），用于验证 .bin 帧数收尾
        (0.2, '/zero_mode', 0.0),
        (1.4, '/stand_mode', 0.0),
        (2.6, '/walk_mode', 0.4),
        (14.2, '/stand_mode', 0.0),
    ]
    END_S = 15.0


class Feeder(Node):
    def __init__(self):
        super().__init__('f1_100hz_replay_feeder')
        self.joint_state_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu/data', 10)
        self.vel_pub = self.create_publisher(Twist, '/cmd_vel_limiter', 10)
        self.triggers = {name: self.create_publisher(Float32, name, 10)
                         for name in ('/zero_mode', '/stand_mode', '/walk_mode')}
        self.cmds = []
        self.latest_pos = dict(INIT)
        self.create_subscription(JointCommand, '/joint_cmd', self.on_cmd, 200)

    def on_cmd(self, msg):
        self.cmds.append((time.time(), list(msg.name), list(msg.position), list(msg.effort),
                          list(msg.stiffness), list(msg.damping)))
        for name, pos, kp in zip(msg.name, msg.position, msg.stiffness):
            if kp > 0.0:  # 串联关节按下发位置跟踪；并联踝保持初始姿态
                self.latest_pos[name] = pos


def main():
    out_csv = sys.argv[1]
    out_json = sys.argv[2]
    rclpy.init()
    node = Feeder()
    t0 = time.time()
    sent = set()
    vx = 0.0
    events = []
    while time.time() - t0 < END_S:
        now = time.time() - t0
        for trigger_time, topic, target_vx in TIMELINE:
            if now >= trigger_time and trigger_time not in sent:
                sent.add(trigger_time)
                vx = target_vx
                if topic:
                    for _ in range(5):
                        node.triggers[topic].publish(Float32(data=1.0))
                    events.append({'t': round(now, 3), 'trigger': topic, 'vx': vx})

        stamp = node.get_clock().now().to_msg()
        msg = JointState()
        msg.header.stamp = stamp
        msg.name = JOINTS
        msg.position = [node.latest_pos[name] for name in JOINTS]
        msg.velocity = [0.0] * len(JOINTS)
        msg.effort = [0.0] * len(JOINTS)
        node.joint_state_pub.publish(msg)

        imu = Imu()
        imu.header.stamp = stamp
        imu.orientation.w = 1.0
        imu.linear_acceleration.z = 9.81
        node.imu_pub.publish(imu)

        twist = Twist()
        twist.linear.x = vx
        node.vel_pub.publish(twist)

        rclpy.spin_once(node, timeout_sec=0.0)
        time.sleep(0.001)
    rclpy.spin_once(node, timeout_sec=0.0)

    times = [row[0] - t0 for row in node.cmds]
    with open(out_csv, 'w', newline='', encoding='utf-8') as handle:
        writer = csv.writer(handle)
        writer.writerow(['t', 'joint', 'position', 'effort', 'stiffness', 'damping'])
        for row in node.cmds:
            rel = row[0] - t0
            for name, pos, eff, kp, kd in zip(row[1], row[2], row[3], row[4], row[5]):
                writer.writerow([f'{rel:.5f}', name, f'{pos:.6f}', f'{eff:.6f}', f'{kp:.3f}', f'{kd:.3f}'])

    publish_gaps = [b - a for a, b in zip(times, times[1:]) if b >= a]
    summary = {
        'events': events,
        'joint_cmd_rows': len(node.cmds),
        'publish_window_s': [round(times[0], 3), round(times[-1], 3)] if times else None,
        'publish_gap_ms_mean': round(1000.0 * sum(publish_gaps) / len(publish_gaps), 3) if publish_gaps else None,
        'publish_gap_ms_p99': round(1000.0 * sorted(publish_gaps)[max(0, int(0.99 * len(publish_gaps)) - 1)], 3) if publish_gaps else None,
    }
    with open(out_json, 'w', encoding='utf-8') as handle:
        json.dump(summary, handle, indent=1)
    print('CMDS=%d saved=%s' % (len(node.cmds), out_csv), flush=True)
    rclpy.shutdown()


if __name__ == '__main__':
    main()