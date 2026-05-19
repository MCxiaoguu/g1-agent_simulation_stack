"""G1 robot in Isaac Sim — SimulationContext + Articulation.

Publishes state on BOTH DDS (for agent/ROS) and ZMQ (for VLA client)
directly from the main loop. No subprocess, no bridge.
"""

from __future__ import annotations

import json

import torch
import zmq

from simulation_platform.bridge.g1_constants import (
    LOWCMD_PORT,
    LOWSTATE_PORT,
    NUM_MOTORS,
    kTopicLowCommand,
    kTopicLowState,
)
from simulation_platform.bridge.dds_zmq_bridge import lowstate_to_dict, dict_to_lowcmd


def run_g1_sim(cfg, app) -> None:
    import isaaclab.sim as sim_utils
    from isaaclab.assets import Articulation
    from isaaclab.sim import SimulationContext, SimulationCfg
    from isaaclab.utils.assets import ISAAC_NUCLEUS_DIR
    from isaaclab_assets.robots.unitree import G1_CFG

    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber
    from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowState_
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_, LowCmd_
    from unitree_sdk2py.utils.crc import CRC

    NUCLEUS_PREFIX = "${NUCLEUS}"

    def resolve_path(path: str) -> str:
        if path.startswith(NUCLEUS_PREFIX):
            return path.replace(NUCLEUS_PREFIX, ISAAC_NUCLEUS_DIR, 1)
        return path

    # -- SimulationContext --
    sim_cfg = SimulationCfg(dt=cfg.physics_dt, device=cfg.device)
    sim = SimulationContext(sim_cfg)

    if cfg.asset_path:
        scene_path = resolve_path(cfg.asset_path)
        print(f"[g1-sim] Spawning scene: {scene_path}")
        scene_cfg = sim_utils.UsdFileCfg(usd_path=scene_path)
        scene_cfg.func("/World/Scene", scene_cfg)

    robot_cfg = G1_CFG.replace(prim_path="/World/G1")
    if cfg.robot and cfg.robot.translation:
        robot_cfg.init_state.pos = cfg.robot.translation
    robot = Articulation(cfg=robot_cfg)

    sim.reset()
    robot.reset()
    print(f"[g1-sim] G1 spawned with {robot.num_joints} joints")

    # -- DDS (for agent/ROS path) --
    ChannelFactoryInitialize(1)
    crc = CRC()

    state_pub = ChannelPublisher("rt/lowstate", LowState_)
    state_pub.Init()

    latest_cmd = [None]

    def on_cmd(msg: LowCmd_):
        if crc.Crc(msg) != msg.crc:
            return
        latest_cmd[0] = msg

    cmd_sub = ChannelSubscriber("rt/lowcmd", LowCmd_)
    cmd_sub.Init(on_cmd, 32)

    low_state = unitree_hg_msg_dds__LowState_()
    print("[g1-sim] DDS channels ready (rt/lowstate pub, rt/lowcmd sub)")

    # -- ZMQ (for VLA client, same protocol as run_g1_server.py) --
    zmq_ctx = zmq.Context()

    zmq_state_pub = zmq_ctx.socket(zmq.PUB)
    zmq_state_pub.bind(f"tcp://0.0.0.0:{LOWSTATE_PORT}")

    zmq_cmd_pull = zmq_ctx.socket(zmq.PULL)
    zmq_cmd_pull.bind(f"tcp://0.0.0.0:{LOWCMD_PORT}")

    print(f"[g1-sim] ZMQ ready (state PUB :{LOWSTATE_PORT}, cmd PULL :{LOWCMD_PORT})")

    # -- Main loop --
    print("[g1-sim] Entering main loop (Ctrl+C to exit)")
    dt = sim.get_physics_dt()
    step_count = 0

    try:
        while app.is_running():
            # --- Read commands from ZMQ (VLA client) ---
            try:
                payload = zmq_cmd_pull.recv(flags=zmq.NOBLOCK)
                msg_dict = json.loads(payload.decode("utf-8"))
                cmd_data = msg_dict.get("data", {})
                cmd = dict_to_lowcmd(cmd_data)
                cmd.crc = crc.Crc(cmd)
                latest_cmd[0] = cmd
            except zmq.Again:
                pass
            except Exception as e:
                if step_count <= 3:
                    print(f"[g1-sim] ZMQ cmd parse error: {e}")

            # --- Apply commands (from ZMQ or DDS) ---
            try:
                cmd = latest_cmd[0]
                if cmd is not None:
                    latest_cmd[0] = None
                    positions = [float(cmd.motor_cmd[i].q) for i in range(min(NUM_MOTORS, robot.num_joints))]
                    target = torch.tensor(positions, dtype=torch.float32, device=cfg.device).unsqueeze(0)
                    robot.set_joint_position_target(target)
            except Exception as e:
                if step_count <= 3:
                    print(f"[g1-sim] cmd apply error: {e}")

            # --- Step sim ---
            sim.step()
            sim.render()
            robot.update(dt)

            # --- Read state ---
            joint_pos = robot.data.joint_pos[0].cpu().tolist()
            joint_vel = robot.data.joint_vel[0].cpu().tolist()
            joint_torque = (
                robot.data.applied_torque[0].cpu().tolist()
                if hasattr(robot.data, "applied_torque") and robot.data.applied_torque is not None
                else [0.0] * robot.num_joints
            )
            root_quat = robot.data.root_quat_w[0].cpu().tolist()

            # --- Publish to DDS (for agent/ROS) ---
            for i in range(min(len(joint_pos), len(low_state.motor_state))):
                low_state.motor_state[i].q = joint_pos[i]
                low_state.motor_state[i].dq = joint_vel[i] if i < len(joint_vel) else 0.0
                low_state.motor_state[i].tau_est = joint_torque[i] if i < len(joint_torque) else 0.0

            if len(root_quat) == 4:
                low_state.imu_state.quaternion[:] = root_quat

            low_state.tick += 1
            low_state.crc = crc.Crc(low_state)
            state_pub.Write(low_state)

            # --- Publish to ZMQ (for VLA client, same format as run_g1_server.py) ---
            state_dict = lowstate_to_dict(low_state)
            zmq_payload = json.dumps({"topic": kTopicLowState, "data": state_dict}).encode("utf-8")
            try:
                zmq_state_pub.send(zmq_payload, zmq.NOBLOCK)
            except zmq.Again:
                pass

            step_count += 1
            if step_count <= 3 or step_count % 500 == 0:
                print(f"[g1-sim] step {step_count} | q[0]={joint_pos[0]:.4f} | tick={low_state.tick}")

    except KeyboardInterrupt:
        print("\n[g1-sim] Shutting down")
    except Exception as e:
        print(f"\n[g1-sim] CRASHED: {e}")
        import traceback
        traceback.print_exc()
    finally:
        zmq_state_pub.close()
        zmq_cmd_pull.close()
        zmq_ctx.term()
        sim.stop()
