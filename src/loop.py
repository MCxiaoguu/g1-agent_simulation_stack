"""Main simulation loop — robot-agnostic, sensor-agnostic."""

from __future__ import annotations

import math
import os
import time
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from scene.task import Task
    from sensors.sensor import SensorMount


def _build_ros2_graph(sensor_mounts: list[SensorMount], domain_id: int = 0) -> object:
    """Create the OmniGraph with clock + all sensor nodes. Returns the impulse attribute."""
    import omni.graph.core as og

    keys = og.Controller.Keys
    graph_path = "/ROS2_Bridge"

    create_nodes = [
        ("OnImpulse", "omni.graph.action.OnImpulseEvent"),
        ("Context", "isaacsim.ros2.bridge.ROS2Context"),
        ("ReadTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
        ("Clock", "isaacsim.ros2.bridge.ROS2PublishClock"),
    ]
    connect = [
        ("OnImpulse.outputs:execOut", "Clock.inputs:execIn"),
        ("Context.outputs:context", "Clock.inputs:context"),
        ("ReadTime.outputs:simulationTime", "Clock.inputs:timeStamp"),
    ]
    set_values = [
        ("Context.inputs:domain_id", domain_id),
        ("Context.inputs:useDomainIDEnvVar", False),
        ("Clock.inputs:topicName", "/clock"),
    ]

    for mount in sensor_mounts:
        s_nodes, s_connect, s_values = mount.sensor.get_omnigraph_nodes()
        create_nodes += s_nodes
        connect += s_connect
        set_values += s_values

    og.Controller.edit(
        {"graph_path": graph_path, "evaluator_name": "execution"},
        {keys.CREATE_NODES: create_nodes, keys.CONNECT: connect, keys.SET_VALUES: set_values},
    )

    impulse_attr = og.Controller.attribute(f"{graph_path}/OnImpulse.state:enableImpulse")
    return impulse_attr


def run_serve(task: Task, app, robot_cls, serve: bool = False, stream: bool = False,
              rtf: float = 1.0) -> None:
    from isaaclab.scene import InteractiveScene
    from isaaclab.sim import SimulationCfg, SimulationContext
    import omni.graph.core as og
    import omni.usd

    from recorder import FixedCameraRecorder

    # Single-robot scenes are kernel-launch-bound on GPU PhysX (~3.7ms/step);
    # CPU PhysX is several times faster here and is required to reach rtf 2.
    sim_device = os.environ.get("SIM_DEVICE", "cuda:0")
    sim_cfg = SimulationCfg(dt=1.0 / 200.0, device=sim_device)
    sim = SimulationContext(sim_cfg)

    # Inject robot articulation config into the task's scene
    robot_art_cfg = robot_cls.get_articulation_cfg()
    robot_art_cfg.init_state.pos = task.robot_start_position
    if getattr(task, "robot_start_rotation", None) is not None:
        robot_art_cfg.init_state.rot = task.robot_start_rotation
    robot_art_cfg = robot_art_cfg.replace(prim_path="/World/envs/env_.*/Robot")

    scene_cfg = task.scene_cfg
    scene_cfg.robot = robot_art_cfg

    scene = InteractiveScene(scene_cfg)

    sim.reset()
    scene.reset()

    # Load the ROS2 bridge extension BEFORE anything imports rclpy: under the
    # Isaac-internal ROS libs (no system humble sourced — it ABI-clashes with
    # Kit; see docs/ros-bridge/isaac-ros2-api-notes.md) rclpy only becomes
    # importable once this extension registers its python path.
    from isaacsim.core.utils.extensions import enable_extension
    enable_extension("isaacsim.ros2.bridge")
    for _ in range(8):
        app.update()

    # Construct robot (snaps to default pose, sets up rclpy)
    articulation = scene.articulations["robot"]
    robot = robot_cls(articulation, sim)

    print(f"[loop] Robot spawned at {task.robot_start_position} with {articulation.num_joints} joints")

    # Spawn sensors as children of their link prims in the articulation
    sensor_mounts = robot.get_sensors()
    robot_prim_path = articulation.cfg.prim_path.replace("/World/envs/env_.*/", "/World/envs/env_0/")
    stage = omni.usd.get_context().get_stage()

    def find_link_prim(link_name: str) -> str:
        for prim in stage.Traverse():
            p = prim.GetPath().pathString
            if p.startswith(robot_prim_path) and p.split("/")[-1] == link_name:
                return p
        raise RuntimeError(f"Link prim '{link_name}' not found under '{robot_prim_path}'")

    for mount in sensor_mounts:
        link_prim_path = find_link_prim(mount.urdf_sensor_link)
        mount.sensor.spawn(link_prim_path)
        print(f"[loop] Sensor {mount.sensor.__class__.__name__} -> {link_prim_path}")

    # Build OmniGraph: clock + all sensor nodes
    impulse_attr = _build_ros2_graph(sensor_mounts,
                                     domain_id=int(os.environ.get("ROS_DOMAIN_ID", "0")))
    for _ in range(5):
        app.update()
    print("[loop] ROS2 graph ready (/clock + sensors)")

    if not serve:
        print("[loop] --serve not specified, exiting after load")
        if stream:
            print("[loop] WebRTC stream active — connect at http://<host-ip>:8211")
            while app.is_running():
                app.update()
        sim.stop()
        return

    robot.start_comms()

    recorders = FixedCameraRecorder.all_from_env()

    dt = sim.get_physics_dt()
    # Decimate state publishing (lowstate/joint_states + their .cpu() syncs) to every
    # Nth physics step. 1 = every step (200 Hz). Useful headroom for rtf > 1.
    state_pub_every = max(1, int(os.environ.get("STATE_PUB_EVERY", "1")))
    if state_pub_every > 1:
        print(f"[loop] state publishing decimated to every {state_pub_every} steps "
              f"({1.0 / (dt * state_pub_every):.0f} Hz sim)")
    if state_pub_every > 2:
        print("[loop] WARNING: lowstate below 100 Hz — SONIC state estimation degrades")
    # Render (+ OmniGraph impulse) cadence in physics steps. 4 = 50Hz at 200Hz
    # physics — the base ROS2 frequency all sensor gates divide from. Raise for
    # rtf > 1 headroom; /clock cadence follows.
    render_every = max(1, int(os.environ.get("RENDER_EVERY", "4")))
    # Real-time-factor pacing: lock sim time to rtf * wall time with absolute
    # deadlines (no drift; the loop runs uncapped if it can't keep up or rtf <= 0).
    print(f"[loop] real-time factor target: {rtf if rtf > 0 else 'uncapped'}")
    # LOOP_PROFILE=1: per-segment wall-time breakdown every 2400 steps.
    profile = os.environ.get("LOOP_PROFILE") == "1"
    prof = {"pre": 0.0, "write": 0.0, "step": 0.0, "render": 0.0, "update": 0.0, "post": 0.0}
    step_count = 0
    loop_t0 = time.monotonic()
    # Reporting clocks, separate from the pacing anchor: lag forgiveness
    # rewrites loop_t0, so rtf derived from it shows the TARGET rate even
    # when the loop persistently can't keep up. Report reality instead.
    wall_start = loop_t0
    win_t = loop_t0
    win_step = 0

    try:
        while app.is_running():
            _t = time.monotonic() if profile else 0.0
            robot.pre_step(dt)
            task.pre_physics_step(scene, articulation, dt, float(sim.current_time))
            if profile:
                _t2 = time.monotonic(); prof["pre"] += _t2 - _t; _t = _t2

            # Scene-wide write: covers the robot articulation AND task rigid
            # objects (e.g. a carried box receiving external grasp wrenches).
            scene.write_data_to_sim()
            if profile:
                _t2 = time.monotonic(); prof["write"] += _t2 - _t; _t = _t2
            sim.step(render=False)
            if profile:
                _t2 = time.monotonic(); prof["step"] += _t2 - _t; _t = _t2

            # Render + fire OmniGraph (clock + sensor publishers) periodically
            if step_count % render_every == 0:
                sim.render()
                og.Controller.set(impulse_attr, True)
                if recorders:
                    root_pos = articulation.data.root_pos_w[0].cpu().tolist()
                    qw, qx, qy, qz = articulation.data.root_quat_w[0].cpu().tolist()
                    root_yaw = math.atan2(2 * (qw * qz + qx * qy),
                                          1 - 2 * (qy * qy + qz * qz))
                    t_render = float(sim.current_time)
                    for rec in recorders:
                        rec.on_render(t_render, root_pos, root_yaw)
            if profile:
                _t2 = time.monotonic(); prof["render"] += _t2 - _t; _t = _t2

            scene.update(dt)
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
                now = time.monotonic()
                wall = now - wall_start
                actual_rtf = (step_count - win_step) * dt / (now - win_t)
                win_t = now
                win_step = step_count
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
