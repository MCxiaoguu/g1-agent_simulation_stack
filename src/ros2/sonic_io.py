"""SONIC ROS 2 command-in / state-out node for the Isaac Sim "SONIC impersonation".

Constructed AFTER enable_extension('isaacsim.ros2.bridge') (robot/g1.py does this
post-boot, same as Ros2SensorBridge) so Isaac's internal humble rclpy + std_msgs are
importable. Single-threaded by design: poll() pumps callbacks with a non-blocking
spin_once from the same thread that drives sim.step() — never add an executor thread,
it would race Isaac's single-threaded kit loop.

Wire contract (see bridge/sonic_payload.py):
  * SUB  ControlPolicy/upper_body_pose  std_msgs/ByteMultiArray  (agent -> sim command)
  * PUB  G1Env/env_state_act            std_msgs/ByteMultiArray  (sim -> agent state)
  * PUB  WBCPolicy/robot_config (optional, latched, once)
"""

from __future__ import annotations

from typing import Any

import msgpack
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import ByteMultiArray

from bridge.sonic_payload import (
    NUM_BODY_DOF,
    bma_encode,
    pack_env_state_act,
    unpack_upper_body_pose,
)
from ros2.config import SonicConfig

# Drain at most this many queued commands per loop tick (spin_once returns instantly
# when the queue is empty, so this just bounds a burst — we only keep the latest).
_MAX_DRAIN = 8


class SonicBridge:
    def __init__(self, cfg: SonicConfig, domain_id: int = 0):
        self._cfg = cfg
        if not rclpy.ok():
            rclpy.init()
        self._node: Node = rclpy.create_node("sim_sonic_io")

        reliable = QoSProfile(
            depth=10,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        self._latest_cmd: dict[str, Any] | None = None
        self._cmd_count = 0
        self._sub = self._node.create_subscription(
            ByteMultiArray, cfg.upper_body_topic, self._on_upper_body_pose, reliable
        )
        self._state_pub = self._node.create_publisher(ByteMultiArray, cfg.state_topic, reliable)
        self._state_msg = ByteMultiArray()
        self._state_index = 0

        if cfg.publish_robot_config:
            latched = QoSProfile(
                depth=1,
                history=HistoryPolicy.KEEP_LAST,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self._config_pub = self._node.create_publisher(
                ByteMultiArray, cfg.robot_config_topic, latched
            )
            self._publish_robot_config()

        print(
            f"[sonic-io] ready: sub {cfg.upper_body_topic} -> "
            f"pub {cfg.state_topic} @ {cfg.state_rate_hz:.0f}Hz (domain {domain_id})",
            flush=True,
        )

    # -- command in --------------------------------------------------------
    def _on_upper_body_pose(self, msg: ByteMultiArray) -> None:
        cmd = unpack_upper_body_pose(msg.data)
        self._latest_cmd = cmd
        self._cmd_count += 1
        if self._cmd_count <= 3 or self._cmd_count % 200 == 0:
            nav = cmd.get("navigate_cmd")
            print(f"[sonic-io] upper_body_pose #{self._cmd_count} navigate_cmd={nav} "
                  f"base_h={cmd.get('base_height_command')}", flush=True)

    def poll(self) -> dict[str, Any] | None:
        """Pump ROS callbacks (non-blocking) and return the latest decoded command map
        (or None if none has arrived). Call once per sim loop iteration."""
        for _ in range(_MAX_DRAIN):
            rclpy.spin_once(self._node, timeout_sec=0.0)
        return self._latest_cmd

    @property
    def command_count(self) -> int:
        return self._cmd_count

    # -- state out ---------------------------------------------------------
    def publish_state(
        self,
        *,
        ros_timestamp: float,
        base_quat: list[float],
        base_ang_vel: list[float],
        body_q: list[float],
        body_dq: list[float],
        **extra: Any,
    ) -> None:
        """Pack + publish G1Env/env_state_act for the current sim state."""
        packed = pack_env_state_act(
            index=self._state_index,
            ros_timestamp=ros_timestamp,
            base_quat=base_quat,
            base_ang_vel=base_ang_vel,
            body_q=body_q,
            body_dq=body_dq,
            **extra,
        )
        self._state_msg.data = bma_encode(packed)
        self._state_pub.publish(self._state_msg)
        self._state_index += 1

    @property
    def state_index(self) -> int:
        return self._state_index

    def _publish_robot_config(self) -> None:
        cfg_map = {
            "control_loop_type": "cpp",
            "num_body_dof": NUM_BODY_DOF,
            "source": "isaac-sim-sonic-impersonation",
        }
        msg = ByteMultiArray()
        msg.data = bma_encode(msgpack.packb(cfg_map, use_bin_type=True))
        self._config_pub.publish(msg)
        print(f"[sonic-io] published latched {self._cfg.robot_config_topic}", flush=True)

    def shutdown(self) -> None:
        self._node.destroy_node()
        print("[sonic-io] shutdown", flush=True)
