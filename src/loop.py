"""Main simulation loop — robot-agnostic, sensor-agnostic."""

from __future__ import annotations

import time
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from scene.task import Task


def run_serve(task: Task, app, robot_cls, serve: bool = False, stream: bool = False) -> None:
    from isaaclab.scene import InteractiveScene
    from isaaclab.sim import SimulationCfg, SimulationContext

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
            sim.step(render=(step_count % 3 == 0))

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
