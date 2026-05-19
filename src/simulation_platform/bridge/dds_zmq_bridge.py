"""DDS-to-ZMQ bridge — copied from lerobot's run_g1_server.py (Apache-2.0).

This is the same bridge that runs on the real robot. In sim, it subscribes
to the DDS topics the main loop publishes (replacing hardware) and forwards
to ZMQ for the VLA client.

Changes from run_g1_server.py:
  - Removed: lerobot imports (ImageServer, g1_utils → our g1_constants)
  - Removed: MotionSwitcherClient (only needed on real hardware)
  - Removed: camera server (not needed for VLA testing)
  - Removed: argparse CLI (controlled programmatically via DDSZMQBridge class)
  - Kept: all serialization functions verbatim
  - Kept: dex3 hand support
  - Kept: ZMQ socket setup, state_forward_loop, cmd_forward_loop
"""

from __future__ import annotations

import base64
import contextlib
import json
import threading
import time
from typing import Any

import zmq
from unitree_sdk2py.core.channel import ChannelPublisher, ChannelSubscriber
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
from unitree_sdk2py.idl.unitree_api.msg.dds_ import Request_, RequestHeader_, RequestIdentity_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_ as hg_LowCmd, LowState_ as hg_LowState
from unitree_sdk2py.utils.crc import CRC

from simulation_platform.bridge.g1_constants import (
    Dex3LeftJointIndex,
    Dex3RightJointIndex,
    LOWCMD_PORT,
    LOWSTATE_PORT,
    kTopicAgvRequest,
    kTopicDex3LeftCommand,
    kTopicDex3LeftState,
    kTopicDex3RightCommand,
    kTopicDex3RightState,
    kTopicLowCommand,
    kTopicLowState,
)

NUM_MOTORS = 35


# ---------------------------------------------------------------------------
# Serialization — copied verbatim from run_g1_server.py
# ---------------------------------------------------------------------------

def lowstate_to_dict(msg: hg_LowState) -> dict[str, Any]:
    """Convert LowState SDK message to a JSON-serializable dictionary."""
    motor_states = []
    for i in range(NUM_MOTORS):
        temp = msg.motor_state[i].temperature
        avg_temp = float(sum(temp) / len(temp)) if isinstance(temp, list) else float(temp)
        motor_states.append(
            {
                "q": float(msg.motor_state[i].q),
                "dq": float(msg.motor_state[i].dq),
                "tau_est": float(msg.motor_state[i].tau_est),
                "temperature": avg_temp,
            }
        )

    return {
        "motor_state": motor_states,
        "imu_state": {
            "quaternion": [float(x) for x in msg.imu_state.quaternion],
            "gyroscope": [float(x) for x in msg.imu_state.gyroscope],
            "accelerometer": [float(x) for x in msg.imu_state.accelerometer],
            "rpy": [float(x) for x in msg.imu_state.rpy],
            "temperature": float(msg.imu_state.temperature),
        },
        "wireless_remote": base64.b64encode(bytes(msg.wireless_remote)).decode("ascii"),
        "mode_machine": int(msg.mode_machine),
    }


def handstate_to_list(msg: Any, joint_index: type) -> list[dict[str, float]]:
    """Convert a HandState_ message to a list of motor dicts for the given joint enum."""
    motors = []
    for joint in joint_index:
        motors.append(
            {
                "q": float(msg.motor_state[joint].q),
                "dq": float(msg.motor_state[joint].dq),
                "tau_est": float(msg.motor_state[joint].tau_est),
            }
        )
    return motors


def dict_to_handcmd(data: list[dict[str, float]], joint_index: type) -> Any:
    """Convert a list of motor command dicts back to a HandCmd_ message."""
    from unitree_sdk2py.idl.default import unitree_hg_msg_dds__HandCmd_

    cmd = unitree_hg_msg_dds__HandCmd_()
    for idx, joint in enumerate(joint_index):
        motor_data = data[idx] if idx < len(data) else {}
        cmd.motor_cmd[joint].mode = (joint & 0x0F) | 0x10
        cmd.motor_cmd[joint].q = motor_data.get("q", 0.0)
        cmd.motor_cmd[joint].dq = motor_data.get("dq", 0.0)
        cmd.motor_cmd[joint].kp = motor_data.get("kp", 1.5)
        cmd.motor_cmd[joint].kd = motor_data.get("kd", 0.2)
        cmd.motor_cmd[joint].tau = motor_data.get("tau", 0.0)
    return cmd


def dict_to_lowcmd(data: dict[str, Any]) -> hg_LowCmd:
    """Convert dictionary back to LowCmd SDK message."""
    cmd = unitree_hg_msg_dds__LowCmd_()
    cmd.mode_pr = data.get("mode_pr", 0)
    cmd.mode_machine = data.get("mode_machine", 0)

    for i, motor_data in enumerate(data.get("motor_cmd", [])):
        cmd.motor_cmd[i].mode = motor_data.get("mode", 0)
        cmd.motor_cmd[i].q = motor_data.get("q", 0.0)
        cmd.motor_cmd[i].dq = motor_data.get("dq", 0.0)
        cmd.motor_cmd[i].kp = motor_data.get("kp", 0.0)
        cmd.motor_cmd[i].kd = motor_data.get("kd", 0.0)
        cmd.motor_cmd[i].tau = motor_data.get("tau", 0.0)

    return cmd


# ---------------------------------------------------------------------------
# Forward loops — copied verbatim from run_g1_server.py
# ---------------------------------------------------------------------------

def state_forward_loop(
    lowstate_sub: ChannelSubscriber,
    lowstate_sock: zmq.Socket,
    state_period: float,
    shutdown_event: threading.Event,
    hand_subs: dict[str, ChannelSubscriber] | None = None,
) -> None:
    """Read observation from DDS and forward to ZMQ clients."""
    last_state_time = 0.0
    fwd_count = 0

    while not shutdown_event.is_set():
        msg = lowstate_sub.Read()
        if msg is None:
            continue

        now = time.time()
        if now - last_state_time >= state_period:
            state_dict = lowstate_to_dict(msg)

            if hand_subs is not None:
                left_msg = hand_subs["left_state"].Read()
                right_msg = hand_subs["right_state"].Read()
                if left_msg is not None:
                    state_dict["left_hand_state"] = handstate_to_list(left_msg, Dex3LeftJointIndex)
                if right_msg is not None:
                    state_dict["right_hand_state"] = handstate_to_list(right_msg, Dex3RightJointIndex)

            payload = json.dumps({"topic": kTopicLowState, "data": state_dict}).encode("utf-8")
            with contextlib.suppress(zmq.Again):
                lowstate_sock.send(payload, zmq.NOBLOCK)
            last_state_time = now

            fwd_count += 1
            if fwd_count <= 3:
                print(f"[dds-zmq-bridge] forwarded state #{fwd_count} to ZMQ (tick={msg.tick})")


def cmd_forward_loop(
    lowcmd_sock: zmq.Socket,
    lowcmd_pub_debug: ChannelPublisher,
    crc: CRC,
    hand_pubs: dict[str, ChannelPublisher] | None = None,
    agv_pub: ChannelPublisher | None = None,
) -> None:
    """Receive commands from ZMQ and forward to DDS, dispatched by topic."""
    while True:
        try:
            payload = lowcmd_sock.recv()
        except zmq.ContextTerminated:
            break
        msg_dict = json.loads(payload.decode("utf-8"))
        topic = msg_dict.get("topic", "")
        data = msg_dict.get("data", {})

        if topic == kTopicLowCommand:
            cmd = dict_to_lowcmd(data)
            cmd.crc = crc.Crc(cmd)
            lowcmd_pub_debug.Write(cmd)

            if hand_pubs is not None:
                left_hand_data = data.get("left_hand_cmd")
                if left_hand_data is not None:
                    left_cmd = dict_to_handcmd(left_hand_data, Dex3LeftJointIndex)
                    hand_pubs["left_cmd"].Write(left_cmd)

                right_hand_data = data.get("right_hand_cmd")
                if right_hand_data is not None:
                    right_cmd = dict_to_handcmd(right_hand_data, Dex3RightJointIndex)
                    hand_pubs["right_cmd"].Write(right_cmd)

        elif topic == kTopicAgvRequest and agv_pub is not None:
            req = Request_(
                RequestHeader_(RequestIdentity_(0, int(data.get("api_id", 0))),
                               None, None),
                str(data.get("parameter", "") or json.dumps(data)),
                [],
            )
            agv_pub.Write(req)


# ---------------------------------------------------------------------------
# Bridge class — wraps run_g1_server.py's main() as a startable object
# ---------------------------------------------------------------------------

class DDSZMQBridge:
    """Same as run_g1_server.py main() but without lerobot/MotionSwitcher."""

    def __init__(self, state_hz: float = 500.0, dex3: bool = False, agv: bool = False):
        self.state_period = 1.0 / state_hz
        self.dex3 = dex3
        self.agv = agv
        self.shutdown = threading.Event()
        self._threads: list[threading.Thread] = []
        self._ctx: zmq.Context | None = None

    def start(self) -> None:
        crc = CRC()

        # DDS channels — same as run_g1_server.py
        lowcmd_pub_debug = ChannelPublisher(kTopicLowCommand, hg_LowCmd)
        lowcmd_pub_debug.Init()

        lowstate_sub = ChannelSubscriber(kTopicLowState, hg_LowState)
        lowstate_sub.Init()

        # Dex3 hand channels — same as run_g1_server.py --dex3
        hand_subs = None
        hand_pubs = None
        if self.dex3:
            from unitree_sdk2py.idl.unitree_hg.msg.dds_ import HandCmd_, HandState_

            left_hand_cmd_pub = ChannelPublisher(kTopicDex3LeftCommand, HandCmd_)
            left_hand_cmd_pub.Init()
            right_hand_cmd_pub = ChannelPublisher(kTopicDex3RightCommand, HandCmd_)
            right_hand_cmd_pub.Init()

            left_hand_state_sub = ChannelSubscriber(kTopicDex3LeftState, HandState_)
            left_hand_state_sub.Init()
            right_hand_state_sub = ChannelSubscriber(kTopicDex3RightState, HandState_)
            right_hand_state_sub.Init()

            hand_subs = {"left_state": left_hand_state_sub, "right_state": right_hand_state_sub}
            hand_pubs = {"left_cmd": left_hand_cmd_pub, "right_cmd": right_hand_cmd_pub}
            print("[dds-zmq-bridge] Dex3-1 hand DDS channels initialized")

        # ZMQ — same as run_g1_server.py
        self._ctx = zmq.Context.instance()

        lowcmd_sock = self._ctx.socket(zmq.PULL)
        lowcmd_sock.bind(f"tcp://0.0.0.0:{LOWCMD_PORT}")

        lowstate_sock = self._ctx.socket(zmq.PUB)
        lowstate_sock.bind(f"tcp://0.0.0.0:{LOWSTATE_PORT}")

        # State forwarding — background thread (same as run_g1_server.py)
        t_state = threading.Thread(
            target=state_forward_loop,
            args=(lowstate_sub, lowstate_sock, self.state_period, self.shutdown, hand_subs),
            daemon=True,
        )
        t_state.start()

        # AGV chassis/lift forwarding — G1-D's AgvClient::Move / HeightAdjust
        agv_pub = None
        if self.agv:
            agv_pub = ChannelPublisher(kTopicAgvRequest, Request_)
            agv_pub.Init()
            print(f"[dds-zmq-bridge] AGV DDS channel initialized ({kTopicAgvRequest})")

        # Command forwarding — background thread
        t_cmd = threading.Thread(
            target=cmd_forward_loop,
            args=(lowcmd_sock, lowcmd_pub_debug, crc, hand_pubs, agv_pub),
            daemon=True,
        )
        t_cmd.start()

        self._threads = [t_state, t_cmd]

        opts = []
        if self.dex3:
            opts.append("dex3")
        if self.agv:
            opts.append("agv")
        opt_str = " + " + "+".join(opts) if opts else ""
        print(f"[dds-zmq-bridge] running (lowstate->zmq, zmq->lowcmd{opt_str})")
        print(f"[dds-zmq-bridge] state PUB on :{LOWSTATE_PORT}, cmd PULL on :{LOWCMD_PORT}")

    def stop(self) -> None:
        self.shutdown.set()
        if self._ctx:
            self._ctx.term()
        for t in self._threads:
            t.join(timeout=2.0)
        print("[dds-zmq-bridge] stopped")
