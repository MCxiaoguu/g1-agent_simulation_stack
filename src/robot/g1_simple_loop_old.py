from __future__ import annotations

import torch


class ElasticBand:
    """Virtual spring-damper on the pelvis root body.

    Applies an external force+torque to hold the robot's base at a target
    position and upright orientation while gravity and joint PD drives settle
    the robot into a natural standing pose with feet on the ground.

    Ported from GR00T-WBC's MuJoCo ElasticBand (unitree_sdk2py_bridge.py).
    """

    def __init__(self, target_pos, kp_pos=10000.0, kd_pos=1000.0, kp_ang=1000.0, kd_ang=10.0):
        self.target_pos = torch.tensor(target_pos, dtype=torch.float32)
        self.kp_pos = kp_pos
        self.kd_pos = kd_pos
        self.kp_ang = kp_ang
        self.kd_ang = kd_ang
        self.enabled = True

    def compute_wrench(self, root_pos, root_quat, root_lin_vel, root_ang_vel):
        """Compute [fx, fy, fz, tx, ty, tz] to apply on the root body."""
        target = self.target_pos.to(root_pos.device)
        delta_pos = target - root_pos
        force = self.kp_pos * delta_pos - self.kd_pos * root_lin_vel

        # Orientation error as rotation vector (small-angle: quat xyz ≈ rotvec/2)
        # root_quat is (w, x, y, z). For upright target, error is just the xyz components.
        rot_err = root_quat[1:4] * 2.0  # approximate rotvec for small angles from identity
        torque = -self.kp_ang * rot_err - self.kd_ang * root_ang_vel

        return torch.cat([force, torque]).unsqueeze(0)


def run_g1_sim(cfg, app) -> None:
    # Kit-dependent imports (require AppLauncher boot above)
    import isaaclab.sim as sim_utils
    from isaaclab.assets import Articulation
    from isaaclab.sim import SimulationCfg, SimulationContext
    from isaaclab.utils.assets import ISAAC_NUCLEUS_DIR
    from robot.g1_cfg import G1_CYLINDER_MODEL_12_DEX_CFG as G1_CFG

    def resolve_path(path: str) -> str:
        if path.startswith("${NUCLEUS}"):
            return path.replace("${NUCLEUS}", ISAAC_NUCLEUS_DIR, 1)
        return path

    # -- SimulationContext --
    sim_cfg = SimulationCfg(dt=cfg.physics_dt, device=cfg.device)
    sim = SimulationContext(sim_cfg)

    if cfg.asset_path:
        scene_path = resolve_path(cfg.asset_path)
        print(f"[g1-sim] Spawning scene: {scene_path}")
        scene_cfg = sim_utils.UsdFileCfg(usd_path=scene_path)
        scene_cfg.func("/World/Scene", scene_cfg)

    robot_config = G1_CFG
    robot_config.init_state.pos = cfg.robot.translation
    robot_config = robot_config.replace(prim_path=cfg.robot.prim_path)

    print("Created robot config")

    robot = Articulation(cfg=robot_config)

    sim.reset()
    robot.reset()

    # Snap the robot back to init pose and set position targets to match.
    init_pos = robot.data.default_joint_pos.clone()
    init_vel = init_pos.new_zeros(init_pos.shape)
    robot.write_joint_state_to_sim(init_pos, init_vel)
    robot.set_joint_position_target(init_pos)
    robot.write_data_to_sim()
    sim.step(render=False)
    robot.update(sim.get_physics_dt())

    # Elastic band holds the pelvis at spawn position while the robot settles
    band = ElasticBand(target_pos=list(cfg.robot.translation))

    print(f"[g1-sim] Robot spawned with {robot.num_joints} joints, gravity on, elastic band active")
    dt = sim.get_physics_dt()
    try:
        while app.is_running():
            # Apply elastic band wrench to the root body
            if band.enabled:
                root_pos = robot.data.root_pos_w[0]
                root_quat = robot.data.root_quat_w[0]
                root_lin_vel = robot.data.root_lin_vel_w[0]
                root_ang_vel = robot.data.root_ang_vel_w[0]
                wrench = band.compute_wrench(root_pos, root_quat, root_lin_vel, root_ang_vel)
                robot.set_external_force_and_torque(
                    wrench[:, :3],
                    wrench[:, 3:],
                    body_ids=[0],
                )

            robot.set_joint_position_target(init_pos)
            robot.write_data_to_sim()
            sim.step()
            robot.update(dt)
            print("step")
    except KeyboardInterrupt:
        print("\n[g1-sim] Shutting down")
    except Exception as e:
        print(f"\n[g1-sim] CRASHED: {e}")
        import traceback
        traceback.print_exc()
    finally:
        sim.stop()