"""Main simulation loop — robot-agnostic, sensor-agnostic."""

from __future__ import annotations

import math
import os
import time
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from scene.task import Task


class _ClockPublisher:
    """rclpy /clock publisher stamped from sim.current_time.

    NOT the OmniGraph ROS2PublishClock + IsaacReadSimulationTime pair: that
    node tracks the Kit/render timeline, which advances at a different rate
    than the physics time that paces rt/lowstate and /joint_states (measured
    0.66x at 200Hz physics with render_every=3). Consumers syncing to the
    robot stream need /clock in the SAME time base: sim.current_time.
    """

    def __init__(self):
        import rclpy
        from rosgraph_msgs.msg import Clock

        if not rclpy.ok():
            rclpy.init()
        self._node = rclpy.create_node("sim_clock_publisher")
        self._pub = self._node.create_publisher(Clock, "/clock", 10)
        self._msg = Clock()

    def publish(self, sim_time: float) -> None:
        self._msg.clock.sec = int(sim_time)
        self._msg.clock.nanosec = int((sim_time - int(sim_time)) * 1e9)
        self._pub.publish(self._msg)


def run_serve(task: Task, app, robot_cls, serve: bool = False, stream: bool = False,
              rtf: float = 1.0) -> None:
    from isaaclab.scene import InteractiveScene
    from isaaclab.sim import SimulationCfg, SimulationContext

    from recorder import FixedCameraRecorder

    # Single-robot scenes are kernel-launch-bound on GPU PhysX (~3.7ms/step);
    # CPU PhysX is several times faster here and is required to reach rtf 2.
    sim_device = os.environ.get("SIM_DEVICE", "cuda:0")
    sim_cfg = SimulationCfg(dt=1.0 / 200.0, device=sim_device)
    sim = SimulationContext(sim_cfg)

    # Inject robot articulation config into the task's scene
    robot_art_cfg = robot_cls.get_articulation_cfg()
    robot_art_cfg.init_state.pos = task.robot_start_position
    robot_art_cfg = robot_art_cfg.replace(prim_path="/World/envs/env_.*/Robot")

    scene_cfg = task.scene_cfg
    scene_cfg.robot = robot_art_cfg

    scene = InteractiveScene(scene_cfg)

    sim.reset()
    scene.reset()

    # Construct robot (snaps to default pose, sets up rclpy)
    articulation = scene.articulations["robot"]
    robot = robot_cls(articulation, sim)

    print(f"[loop] Robot spawned at {task.robot_start_position} with {articulation.num_joints} joints")

    clock_pub = _ClockPublisher()
    print("[loop] /clock publisher ready (rclpy, sim.current_time)")

    if not serve:
        print("[loop] --serve not specified, exiting after load")
        if stream:
            print("[loop] WebRTC stream active — connect at http://<host-ip>:8211")
            while app.is_running():
                app.update()
        sim.stop()
        return

    robot.start_comms()

    recorder = FixedCameraRecorder.from_env()

    dt = sim.get_physics_dt()
    # Decimate state publishing (lowstate/joint_states + their .cpu() syncs) to every
    # Nth physics step. 1 = every step (200 Hz). Useful headroom for rtf > 1.
    state_pub_every = max(1, int(os.environ.get("STATE_PUB_EVERY", "1")))
    if state_pub_every > 1:
        print(f"[loop] state publishing decimated to every {state_pub_every} steps "
              f"({1.0 / (dt * state_pub_every):.0f} Hz sim)")
    if state_pub_every > 2:
        print("[loop] WARNING: lowstate below 100 Hz — SONIC state estimation degrades")
    # Render (+ /clock impulse) cadence in physics steps. Raise for rtf > 1
    # headroom; /clock cadence follows (sim-time spacing = RENDER_EVERY * dt).
    render_every = max(1, int(os.environ.get("RENDER_EVERY", "3")))
    # Real-time-factor pacing: lock sim time to rtf * wall time with absolute
    # deadlines (no drift; the loop runs uncapped if it can't keep up or rtf <= 0).
    print(f"[loop] real-time factor target: {rtf if rtf > 0 else 'uncapped'}")
    # LOOP_PROFILE=1: per-segment wall-time breakdown every 2400 steps.
    profile = os.environ.get("LOOP_PROFILE") == "1"
    prof = {"pre": 0.0, "write": 0.0, "step": 0.0, "render": 0.0, "update": 0.0, "post": 0.0}
    step_count = 0
    loop_t0 = time.monotonic()

    try:
        while app.is_running():
            _t = time.monotonic() if profile else 0.0
            robot.pre_step(dt)
            if profile:
                _t2 = time.monotonic(); prof["pre"] += _t2 - _t; _t = _t2

            articulation.write_data_to_sim()
            if profile:
                _t2 = time.monotonic(); prof["write"] += _t2 - _t; _t = _t2
            sim.step(render=False)
            if profile:
                _t2 = time.monotonic(); prof["step"] += _t2 - _t; _t = _t2

            # Render + publish /clock periodically
            if step_count % render_every == 0:
                sim.render()
                clock_pub.publish(float(sim.current_time))
                if recorder is not None:
                    recorder.on_render(float(sim.current_time))
            if profile:
                _t2 = time.monotonic(); prof["render"] += _t2 - _t; _t = _t2

            articulation.update(dt)
            if profile:
                _t2 = time.monotonic(); prof["update"] += _t2 - _t; _t = _t2
            if step_count % state_pub_every == 0:
                robot.post_step(step_count, dt, float(sim.current_time))
            if profile:
                _t2 = time.monotonic(); prof["post"] += _t2 - _t
                if step_count and step_count % 2400 == 0:
                    total = sum(prof.values())
                    parts = " ".join(f"{k}={v * 1000 / 2400:.2f}ms" for k, v in prof.items())
                    print(f"[prof] per-step avg: {parts} | sum={total * 1000 / 2400:.2f}ms")
                    for k in prof:
                        prof[k] = 0.0

            step_count += 1
            if rtf > 0:
                lag = (loop_t0 + step_count * dt / rtf) - time.monotonic()
                if lag > 0:
                    time.sleep(lag)
                elif lag < -0.25:
                    # Forgive backlog after a one-time stall (shader warmup, USD
                    # GC): repaying it would sprint sim time at the machine's max
                    # rate, exactly the off-rtf burst the agent must not see.
                    loop_t0 -= lag
            if step_count % 240 == 0:
                wall = time.monotonic() - loop_t0
                actual_rtf = step_count * dt / wall
                px, py, pz = articulation.data.root_pos_w[0].cpu().tolist()
                qw, qx, qy, qz = articulation.data.root_quat_w[0].cpu().tolist()
                yaw = math.degrees(math.atan2(2 * (qw * qz + qx * qy),
                                              1 - 2 * (qy * qy + qz * qz)))
                print(f"[loop] step={step_count} rtf={actual_rtf:.2f}x sim={step_count*dt:.1f}s "
                      f"wall={wall:.1f}s root=[{px:+.2f},{py:+.2f},{pz:+.2f}] yaw={yaw:+.0f}")

    except KeyboardInterrupt:
        print("\n[loop] Shutting down")
    except Exception as e:
        print(f"\n[loop] CRASHED: {e}")
        import traceback
        traceback.print_exc()
    finally:
        robot.shutdown()
        sim.stop()
