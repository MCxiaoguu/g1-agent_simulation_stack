#!/usr/bin/env python3
"""Standalone SONIC interface tester — drives the sim as if we were the agent's SONIC
command source, and verifies the robot walks.

This impersonates the agent's MotionModeManager: it PUBLISHES the exact
ControlPolicy/upper_body_pose payload (msgpack over std_msgs/ByteMultiArray) and
SUBSCRIBES to the sim's G1Env/env_state_act (the topic the SONIC sim newly publishes)
plus the ground-truth odometry, so you can confirm a navigate_cmd actually moves the
robot.

Self-contained: depends only on rclpy + msgpack (no simulation-platform / g1-agent
import), so it runs from any container. It does NOT modify g1-agent.

Run (e.g. inside the agent container, domain 0):
    python3 /tmp/sonic_test_pub.py --vx 0.5 --duration 8
    python3 /tmp/sonic_test_pub.py --wz 0.4 --duration 6        # turn in place
    python3 /tmp/sonic_test_pub.py --vx 0.0 --listen-only       # just watch state

ByteMultiArray.data: rosidl requires each element be a single-byte `bytes`. We encode
[bytes([b]) for b in packed] (works on every rclpy build); we decode liberally
(b"".join for bytes-elements, bytes() for int/array) so we read both forms.
"""

from __future__ import annotations

import argparse
import time

import msgpack
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import ByteMultiArray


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


class SonicTester(Node):
    def __init__(self, args):
        super().__init__("sonic_test_pub")
        self._args = args
        qos = QoSProfile(depth=10, history=HistoryPolicy.KEEP_LAST,
                         reliability=ReliabilityPolicy.RELIABLE)

        self._cmd_pub = self.create_publisher(ByteMultiArray, args.topic_cmd, qos)
        self.create_subscription(ByteMultiArray, args.topic_state, self._on_state, qos)
        self._state_count = 0
        self._last_state = None

        self._odom0 = None
        self._odom_last = None
        if args.odom_topic:
            self.create_subscription(Odometry, args.odom_topic, self._on_odom, qos)

        if not args.listen_only:
            self.create_timer(1.0 / args.rate, self._publish_cmd)
        self.create_timer(1.0, self._report)
        self._t0 = time.monotonic()
        self.get_logger().info(
            f"pub {args.topic_cmd} navigate_cmd=[{args.vx},{args.vy},{args.wz}] "
            f"base_h={args.base_height} @ {args.rate}Hz | sub {args.topic_state}"
            + (f" + {args.odom_topic}" if args.odom_topic else "")
        )

    def _publish_cmd(self):
        payload = {
            "navigate_cmd": [float(self._args.vx), float(self._args.vy), float(self._args.wz)],
            "base_height_command": float(self._args.base_height),
            "locomotion_mode": 0,
        }
        msg = ByteMultiArray()
        msg.data = _bma_encode(msgpack.packb(payload, use_bin_type=True))
        self._cmd_pub.publish(msg)

    def _on_state(self, msg: ByteMultiArray):
        self._state_count += 1
        self._last_state = msgpack.unpackb(_bma_to_bytes(msg.data), raw=False)

    def _on_odom(self, msg):
        p = msg.pose.pose.position
        xy = (p.x, p.y, p.z)
        if self._odom0 is None:
            self._odom0 = xy
        self._odom_last = xy

    def _report(self):
        elapsed = time.monotonic() - self._t0
        line = f"[{elapsed:4.1f}s] env_state_act msgs={self._state_count}"
        if self._last_state is not None:
            bq = self._last_state.get("body_q") or []
            line += (f" | keys={len(self._last_state)} body_q[{len(bq)}]"
                     f" base_quat={[round(v,3) for v in (self._last_state.get('base_quat') or [])]}")
        if self._odom_last is not None and self._odom0 is not None:
            dx = self._odom_last[0] - self._odom0[0]
            dy = self._odom_last[1] - self._odom0[1]
            dist = (dx * dx + dy * dy) ** 0.5
            line += (f" | odom xy=({self._odom_last[0]:+.2f},{self._odom_last[1]:+.2f})"
                     f" moved={dist:.2f}m")
        print(line, flush=True)
        if self._args.duration > 0 and elapsed >= self._args.duration:
            moved = 0.0
            if self._odom_last is not None and self._odom0 is not None:
                moved = ((self._odom_last[0] - self._odom0[0]) ** 2
                         + (self._odom_last[1] - self._odom0[1]) ** 2) ** 0.5
            verdict = "WALKED" if moved > 0.05 else ("state-only OK" if self._state_count else "NO DATA")
            print(f"=== done: env_state_act msgs={self._state_count}, moved={moved:.2f}m -> {verdict} ===",
                  flush=True)
            raise SystemExit(0 if self._state_count else 2)


def main():
    ap = argparse.ArgumentParser(description="SONIC interface tester (publish upper_body_pose, watch env_state_act + odom)")
    ap.add_argument("--vx", type=float, default=0.5, help="forward m/s (navigate_cmd[0])")
    ap.add_argument("--vy", type=float, default=0.0, help="lateral m/s (navigate_cmd[1])")
    ap.add_argument("--wz", type=float, default=0.0, help="yaw rad/s (navigate_cmd[2])")
    ap.add_argument("--base-height", type=float, default=0.78)
    ap.add_argument("--rate", type=float, default=50.0, help="command publish Hz")
    ap.add_argument("--duration", type=float, default=8.0, help="seconds (0 = run until Ctrl+C)")
    ap.add_argument("--listen-only", action="store_true", help="don't publish, just watch state")
    ap.add_argument("--topic-cmd", default="ControlPolicy/upper_body_pose")
    ap.add_argument("--topic-state", default="G1Env/env_state_act")
    ap.add_argument("--odom-topic", default="/rtabmap/odom")
    args = ap.parse_args()

    rclpy.init()
    node = SonicTester(args)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
