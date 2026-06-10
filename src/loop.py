"""Main simulation loop — robot-agnostic, sensor-agnostic."""

from __future__ import annotations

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


def run_serve(task: Task, app, robot_cls, serve: bool = False, stream: bool = False) -> None:
    from isaacsim.core.utils.extensions import enable_extension
    from isaaclab.scene import InteractiveScene
    from isaaclab.sim import SimulationCfg, SimulationContext
    import omni.graph.core as og
    import omni.usd

    sim_cfg = SimulationCfg(dt=1.0 / 200.0, device="cuda:0")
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

    # Spawn sensors as children of their link prims in the articulation
    enable_extension("isaacsim.ros2.bridge")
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
    impulse_attr = _build_ros2_graph(sensor_mounts)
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

    dt = sim.get_physics_dt()
    step_count = 0
    loop_t0 = time.monotonic()

    try:
        while app.is_running():
            robot.pre_step(dt)

            articulation.write_data_to_sim()
            sim.step(render=False)

            # Render at 50Hz (every 4th physics step at 200Hz). This is the base
            # ROS2 frequency — all OmniGraph sensor gates divide from this rate.
            if step_count % 4 == 0:
                sim.render()
                og.Controller.set(impulse_attr, True)

            articulation.update(dt)
            robot.post_step(step_count, dt, float(sim.current_time))

            step_count += 1
            if step_count % 240 == 0:
                wall = time.monotonic() - loop_t0
                rtf = step_count * dt / wall
                print(f"[loop] step={step_count} rtf={rtf:.2f}x sim={step_count*dt:.1f}s wall={wall:.1f}s")

    except KeyboardInterrupt:
        print("\n[loop] Shutting down")
    except Exception as e:
        print(f"\n[loop] CRASHED: {e}")
        import traceback
        traceback.print_exc()
    finally:
        robot.shutdown()
        sim.stop()
