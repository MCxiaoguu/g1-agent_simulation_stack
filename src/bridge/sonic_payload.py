"""GEAR-SONIC ROS 2 payload (de)serialization — msgpack over std_msgs/ByteMultiArray.

Kit-free (no omni / no rclpy), so it is unit-testable on any Python with `msgpack`.
This is the wire contract the Isaac Sim "SONIC impersonation" speaks to the unmodified
g1-agent stack:

  * SUBSCRIBE  ControlPolicy/upper_body_pose  (agent -> sim)  : the command
  * PUBLISH    G1Env/env_state_act            (sim   -> agent): the robot state

Both are std_msgs/ByteMultiArray whose `.data` carries a msgpack-encoded map. The
env_state_act field set + order mirrors NVlabs/GR00T-WholeBodyControl
gear_sonic_deploy ros2_output_handler.hpp (parse_state_logger_state_to_msgpack);
the upper_body_pose keys mirror ros2_input_handler.hpp (ControlGoalMsg).

ByteMultiArray.data encoding (THE gotcha — verified in-container):
  Isaac Sim's rosidl-generated rclpy setter requires each element of `.data` to be a
  single-byte `bytes` object. `list(msgpack.packb(...))` (a list of ints, as the
  design doc / agent manager_node write) is REJECTED by that setter. So on the sim
  side we encode `[bytes([b]) for b in packed]` and decode `b"".join(data)`. The DDS
  wire is the same octet sequence either way, so this interops with the agent's
  differently-built rclpy. `bma_to_bytes` is liberal and accepts every shape the wire
  can hand back (list[bytes], list[int], bytes/bytearray, array) so we never desync.
"""

from __future__ import annotations

from typing import Any

import msgpack

# base_height_command band (ros2_input_handler.hpp): clamp [0.1, 0.88]; >=0.72 walk.
# (Topic names + nominal height live in ros2.config.SonicConfig — the single source of truth.)
BASE_HEIGHT_MIN = 0.1
BASE_HEIGHT_MAX = 0.88

NUM_BODY_DOF = 29
NUM_HAND_DOF = 7


# ---------------------------------------------------------------------------
# ByteMultiArray.data <-> bytes
# ---------------------------------------------------------------------------

def bma_encode(packed: bytes) -> list[bytes]:
    """msgpack bytes -> ByteMultiArray.data for Isaac's rclpy (list of 1-byte `bytes`)."""
    return [packed[i:i + 1] for i in range(len(packed))]


def bma_to_bytes(data: Any) -> bytes:
    """ByteMultiArray.data (any rclpy/DDS shape) -> the original msgpack bytes.

    Handles: bytes/bytearray, array('B'), list[int] (the agent/list(packb) form on a
    lenient rclpy), and list[bytes]/tuple[bytes] (Isaac's rclpy canonical form).
    """
    if isinstance(data, (bytes, bytearray)):
        return bytes(data)
    if data is None:
        return b""
    items = list(data)
    if not items:
        return b""
    if isinstance(items[0], (bytes, bytearray)):
        return b"".join(bytes(x) for x in items)
    return bytes(bytearray(int(x) & 0xFF for x in items))


# ---------------------------------------------------------------------------
# Command in: ControlPolicy/upper_body_pose
# ---------------------------------------------------------------------------

def unpack_upper_body_pose(data: Any) -> dict[str, Any]:
    """Decode a ControlPolicy/upper_body_pose ByteMultiArray.data into the command map.

    Keys (all optional, per ControlGoalMsg): navigate_cmd[3]=[vx,vy,wz],
    base_height_command(float), wrist_pose[14], left_hand_joint[7],
    right_hand_joint[7], locomotion_mode(int), toggle_policy_action(bool),
    ros_timestamp(float). Unknown keys are preserved. `raw=False` keeps str keys.
    """
    return msgpack.unpackb(bma_to_bytes(data), raw=False)


# ---------------------------------------------------------------------------
# State out: G1Env/env_state_act
# ---------------------------------------------------------------------------

def pack_env_state_act(
    *,
    index: int,
    ros_timestamp: float,
    base_quat: list[float],          # [w, x, y, z]
    base_ang_vel: list[float],       # [wx, wy, wz]
    body_q: list[float],             # [29] canonical (G1_29_JOINT_NAMES) order, absolute rad
    body_dq: list[float],            # [29]
    last_action: list[float] | None = None,        # [29]; defaults to body_q (target echo)
    body_torso_quat: list[float] | None = None,    # [w,x,y,z]; defaults to base_quat
    body_torso_ang_vel: list[float] | None = None,  # [3]; defaults to base_ang_vel
    left_hand_q: list[float] | None = None,        # [7]
    left_hand_dq: list[float] | None = None,
    right_hand_q: list[float] | None = None,
    right_hand_dq: list[float] | None = None,
    last_left_hand_action: list[float] | None = None,
    last_right_hand_action: list[float] | None = None,
    token_state: list[float] | None = None,
) -> bytes:
    """Build the env_state_act msgpack payload (plain msgpack, float64 arrays).

    Field set + order mirror the C++ ros2_output_handler.hpp output. The agent's
    sonic_state_bridge only reads body_q (+ optional body_dq); the rest is published
    for fidelity / other consumers. token_state defaults to [] (agent tolerates it).
    """
    zeros_hand = [0.0] * NUM_HAND_DOF
    payload = {
        "control_loop_type": "cpp",
        "index": int(index),
        "ros_timestamp": float(ros_timestamp),
        "base_quat": [float(v) for v in base_quat],
        "base_ang_vel": [float(v) for v in base_ang_vel],
        "body_torso_quat": [float(v) for v in (body_torso_quat if body_torso_quat is not None else base_quat)],
        "body_torso_ang_vel": [float(v) for v in (body_torso_ang_vel if body_torso_ang_vel is not None else base_ang_vel)],
        "body_q": [float(v) for v in body_q],
        "body_dq": [float(v) for v in body_dq],
        "last_action": [float(v) for v in (last_action if last_action is not None else body_q)],
        "left_hand_q": [float(v) for v in (left_hand_q if left_hand_q is not None else zeros_hand)],
        "left_hand_dq": [float(v) for v in (left_hand_dq if left_hand_dq is not None else zeros_hand)],
        "right_hand_q": [float(v) for v in (right_hand_q if right_hand_q is not None else zeros_hand)],
        "right_hand_dq": [float(v) for v in (right_hand_dq if right_hand_dq is not None else zeros_hand)],
        "last_left_hand_action": [float(v) for v in (last_left_hand_action if last_left_hand_action is not None else zeros_hand)],
        "last_right_hand_action": [float(v) for v in (last_right_hand_action if last_right_hand_action is not None else zeros_hand)],
        "token_state": [float(v) for v in (token_state if token_state is not None else [])],
    }
    return msgpack.packb(payload, use_bin_type=True)
