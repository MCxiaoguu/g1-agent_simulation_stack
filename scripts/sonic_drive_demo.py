#!/usr/bin/env python3
"""Scripted SONIC-interface demo driver — publishes a multi-phase navigate_cmd
trajectory (forward -> turn -> forward) at 50 Hz so the sim's 1s command-timeout
watchdog never trips, giving one continuous clip. Mirrors the agent's
MotionModeManager command source exactly (ControlPolicy/upper_body_pose, msgpack
over std_msgs/ByteMultiArray). Watches G1Env/env_state_act + /rtabmap/odom and
prints progress. Self-contained (rclpy + msgpack only); does NOT modify g1-agent.
"""
from __future__ import annotations

import time

import msgpack
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import ByteMultiArray

# (vx m/s, vy m/s, wz rad/s, seconds)
PHASES = [
    (0.0, 0.0, 0.0, 1.5),   # stand (show upright, not flailing)
    (0.6, 0.0, 0.0, 8.0),   # walk forward down the aisle (~4.8 m)
    (0.0, 0.0, 0.0, 1.0),   # settle
    (0.0, 0.0, 0.5, 3.1),   # turn left in place (~88 deg)
    (0.0, 0.0, 0.0, 1.0),   # settle
    (0.6, 0.0, 0.0, 6.0),   # walk forward in the new heading (~3.6 m)
    (0.0, 0.0, 0.0, 1.5),   # stand
]
BASE_H = 0.78
RATE = 50.0


def _bma_encode(packed: bytes) -> list:
    return [packed[i:i + 1] for i in range(len(packed))]


def _bma_to_bytes(data) -> bytes:
    if isinstance(data, (bytes, bytearray)):
        return bytes(data)
    items = list(data)
    if not items:
        return b""
    if isinstance(items[0], (bytes, bytearray)):
        return b"".join(bytes(x) for x in items)
    return bytes(bytearray(int(x) & 0xFF for x in items))


class Demo(Node):
    def __init__(self):
        super().__init__("sonic_drive_demo")
        qos = QoSProfile(depth=10, history=HistoryPolicy.KEEP_LAST,
                         reliability=ReliabilityPolicy.RELIABLE)
        self._pub = self.create_publisher(ByteMultiArray, "ControlPolicy/upper_body_pose", qos)
        self.create_subscription(ByteMultiArray, "G1Env/env_state_act", self._on_state, qos)
        self.create_subscription(Odometry, "/rtabmap/odom", self._on_odom, qos)
        self._states = 0
        self._odom0 = None
        self._odom = None
        self._t0 = time.monotonic()
        self._phase_i = 0
        self._phase_t0 = self._t0
        self.create_timer(1.0 / RATE, self._tick)
        self.create_timer(1.0, self._report)
        self.get_logger().info("driving scripted trajectory: forward -> turn -> forward")

    def _on_state(self, msg):
        self._states += 1

    def _on_odom(self, msg):
        p = msg.pose.pose.position
        if self._odom0 is None:
            self._odom0 = (p.x, p.y)
        self._odom = (p.x, p.y)

    def _cur_phase(self):
        now = time.monotonic()
        while self._phase_i < len(PHASES):
            vx, vy, wz, dur = PHASES[self._phase_i]
            if now - self._phase_t0 <= dur:
                return vx, vy, wz
            self._phase_t0 += dur
            self._phase_i += 1
        return None

    def _tick(self):
        ph = self._cur_phase()
        if ph is None:
            print("=== trajectory complete ===", flush=True)
            raise SystemExit(0)
        vx, vy, wz = ph
        payload = {"navigate_cmd": [vx, vy, wz], "base_height_command": BASE_H, "locomotion_mode": 0}
        m = ByteMultiArray()
        m.data = _bma_encode(msgpack.packb(payload, use_bin_type=True))
        self._pub.publish(m)

    def _report(self):
        el = time.monotonic() - self._t0
        line = f"[{el:4.1f}s] phase={self._phase_i} env_state_act={self._states}"
        if self._odom is not None and self._odom0 is not None:
            dx, dy = self._odom[0] - self._odom0[0], self._odom[1] - self._odom0[1]
            line += f" | odom=({self._odom[0]:+.2f},{self._odom[1]:+.2f}) moved={ (dx*dx+dy*dy)**0.5:.2f}m"
        print(line, flush=True)


def main():
    rclpy.init()
    n = Demo()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
