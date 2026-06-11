"""Box-carry task: warehouse + a cardboard box the G1 carries in its hands.

Scene: Simple_Warehouse + a 1 kg box spawned on the floor beside the robot.
This robot build has no finger actuation (the Dex3 hands are welded open), so
"holding" is a two-hand virtual grasp, the same spring-damper pattern as the
pelvis ElasticBand: once BOX_ATTACH_FILE appears the box is placed at the
midpoint between the palms and a PD wrench keeps it there (position toward
the palm midpoint, orientation toward the robot's heading, level), with the
reaction force split across the two wrist bodies so the arms carry the real
load. Pair with ARM_OVERRIDE_MODE=carry so the arms hold a carry pose instead
of swinging with the gait.

Env:
  BOX_ATTACH_FILE   trigger file — attach the box once it exists
  BOX_GRASP_MODE    "spring" (virtual grasp wrench, default) or "clamp"
                    (purely physical: the box is PLACED between the palms,
                    resting on the welded-open thumbs, and held only by the
                    arms squeezing it — pair with ARM_OVERRIDE_MODE=clamp)
  BOX_WIDTH/BOX_DEPTH/BOX_HEIGHT/BOX_MASS  box geometry/mass overrides
  BOX_Z_OFF         clamp placement: box center height above palm midpoint
  BOX_GRASP_KP      spring position stiffness N/m   (default 600)
  BOX_GRASP_KD      spring position damping  N·s/m  (default 50)
  BOX_GRASP_KP_ANG  spring orientation stiffness    (default 8)
  BOX_GRASP_KD_ANG  spring orientation damping      (default 0.5)
  BOX_GRASP_FMAX    spring force clamp N            (default 120)
"""

from __future__ import annotations

import os
from typing import TYPE_CHECKING

import isaaclab.sim as sim_utils
from isaaclab.assets import AssetBaseCfg, RigidObjectCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sim.spawners.from_files.from_files_cfg import UsdFileCfg
from isaaclab.utils import configclass
from isaaclab.utils.assets import ISAAC_NUCLEUS_DIR

from scene.task import Task

if TYPE_CHECKING:
    import torch
    from isaaclab.assets import Articulation
    from isaaclab.scene import InteractiveScene

BOX_SIZE = (
    float(os.environ.get("BOX_DEPTH", "0.24")),
    float(os.environ.get("BOX_WIDTH", "0.26")),   # between the palms
    float(os.environ.get("BOX_HEIGHT", "0.18")),
)
BOX_MASS = float(os.environ.get("BOX_MASS", "1.0"))
BOX_COLOR = tuple(
    float(v) for v in os.environ.get("BOX_COLOR", "0.58,0.39,0.20").split(",")
)


def _generate_crate_usd() -> str:
    """Author a waisted crate as one compound rigid body (three cuboids).

    The narrow waist sits between the palms and the wide flanges above/below
    them turn the two-hand clamp into FORM CLOSURE — the box cannot translate
    vertically without prying the palms apart, so the hold is real contact
    force, no friction budget and no virtual grasp needed.
    All physics (rigid body, mass, per-shape colliders) is baked into the USD.
    """
    depth = BOX_SIZE[0]
    waist_w = BOX_SIZE[1]
    # Wide flange lips: the squeeze settles at slightly different palm gaps
    # run to run (~0.217-0.225 m); the lips must overlap the palm tops by
    # several cm at the WIDE end of that range or the pre-seated crate can
    # slide off before the grip closes.
    flange_w = waist_w + 0.12
    # The waist must be TALLER than the hand's vertical extent (palm + welded
    # thumb), or the flanges collide with the hands at insert and torque the
    # crate out of the grip. In steady carry the hands hold the waist exactly
    # like a flat box; the flanges are safety stops that only engage if the
    # crate starts to slip vertically.
    waist_h = BOX_SIZE[2]
    flange_h = 0.04
    r, g, b = BOX_COLOR
    cubes = [
        ("waist", waist_w, waist_h, 0.0),
        ("top", flange_w, flange_h, waist_h / 2 + flange_h / 2),
        ("bottom", flange_w, flange_h, -(waist_h / 2 + flange_h / 2)),
    ]
    parts = []
    for name, w, h, z in cubes:
        parts.append(f'''
    def Cube "{name}" (prepend apiSchemas = ["PhysicsCollisionAPI"])
    {{
        double size = 1
        double3 xformOp:translate = (0, 0, {z})
        float3 xformOp:scale = ({depth}, {w}, {h})
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]
        color3f[] primvars:displayColor = [({r}, {g}, {b})]
    }}''')
    usda = f'''#usda 1.0
(
    defaultPrim = "Crate"
    metersPerUnit = 1
    upAxis = "Z"
)

def Xform "Crate" (
    prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]
)
{{
    float physics:mass = {BOX_MASS}
{"".join(parts)}
}}
'''
    path = "/tmp/box_carry_crate.usda"
    with open(path, "w") as f:
        f.write(usda)
    print(f"[BoxCarry] crate USD generated: waist {waist_w:.2f} m, flanges "
          f"{flange_w:.2f} m, mass {BOX_MASS} kg -> {path}", flush=True)
    return path


if os.environ.get("BOX_SHAPE", "cuboid") == "crate":
    _BOX_SPAWN = UsdFileCfg(usd_path=_generate_crate_usd())
    _BOX_FLOOR_Z = 0.10  # half of waist + two flanges
else:
    _BOX_SPAWN = sim_utils.CuboidCfg(
        size=BOX_SIZE,
        rigid_props=sim_utils.RigidBodyPropertiesCfg(disable_gravity=False),
        mass_props=sim_utils.MassPropertiesCfg(mass=BOX_MASS),
        collision_props=sim_utils.CollisionPropertiesCfg(),
        # High friction matters for the physical clamp grasp: the robot
        # hands carry static/dynamic 1.0 with combine_mode max already.
        physics_material=sim_utils.RigidBodyMaterialCfg(
            static_friction=1.2,
            dynamic_friction=1.0,
            friction_combine_mode="max",
        ),
        visual_material=sim_utils.PreviewSurfaceCfg(
            diffuse_color=BOX_COLOR,
            roughness=0.8,
        ),
    )
    _BOX_FLOOR_Z = BOX_SIZE[2] / 2


@configclass
class BoxCarrySceneCfg(InteractiveSceneCfg):
    warehouse = AssetBaseCfg(
        prim_path="/World/Warehouse",
        spawn=UsdFileCfg(
            usd_path=f"{ISAAC_NUCLEUS_DIR}/Environments/Simple_Warehouse/warehouse.usd",
        ),
    )
    box = RigidObjectCfg(
        prim_path="/World/envs/env_.*/Box",
        init_state=RigidObjectCfg.InitialStateCfg(pos=(0.9, -0.7, _BOX_FLOOR_Z)),
        spawn=_BOX_SPAWN,
    )
    light = AssetBaseCfg(
        prim_path="/World/light",
        spawn=sim_utils.DomeLightCfg(color=(0.75, 0.75, 0.75), intensity=3000.0),
    )


class BoxCarry(Task):
    robot_start_position = (0.0, 0.0, 0.76)
    scene_cfg = BoxCarrySceneCfg(num_envs=1, env_spacing=2.5)

    def __init__(self):
        super().__init__()
        self._trigger = os.environ.get("BOX_ATTACH_FILE")
        self._grasp_mode = os.environ.get("BOX_GRASP_MODE", "spring")
        self._z_off = float(os.environ.get("BOX_Z_OFF", "0.03"))
        # Clamp seating: the insert depends on palm micro-alignment and only
        # catches ~half the time — so verify the crate actually seated and
        # re-place it if it slipped, then trigger the preload squeeze (the
        # task owns ARM_SQUEEZE2_FILE; the orchestrator no longer touches it).
        self._squeeze2_file = os.environ.get("ARM_SQUEEZE2_FILE")
        self._seated = False
        self._retries = 0
        self._attach_t = None
        self._place_z = None
        self._kp = float(os.environ.get("BOX_GRASP_KP", "600"))
        self._kd = float(os.environ.get("BOX_GRASP_KD", "50"))
        self._kp_ang = float(os.environ.get("BOX_GRASP_KP_ANG", "8"))
        self._kd_ang = float(os.environ.get("BOX_GRASP_KD_ANG", "0.5"))
        self._fmax = float(os.environ.get("BOX_GRASP_FMAX", "120"))
        self._attached = False
        self._check = 0
        self._mon = 0
        self._wrist_ids = None
        self._palm_off = None

    def _place_box(self, robot: Articulation, box, sim_time: float) -> None:
        import torch
        import isaaclab.utils.math as mu

        target_pos, _, target_quat = self._grasp_frame(robot)
        lw, rw = self._wrist_ids
        wq = robot.data.body_quat_w[0, [lw, rw]]
        wp = robot.data.body_pos_w[0, [lw, rw]]
        palms = wp + mu.quat_apply(wq, self._palm_off)
        gap = (palms[0] - palms[1]).norm().item()
        if self._grasp_mode == "clamp":
            target_pos = target_pos + torch.tensor(
                [0.0, 0.0, self._z_off], device=robot.device)
        pose = torch.cat([target_pos, target_quat]).unsqueeze(0)
        box.write_root_pose_to_sim(pose)
        box.write_root_velocity_to_sim(torch.zeros(1, 6, device=robot.device))
        self._attach_t = sim_time
        self._place_z = float(target_pos[2].item())
        print(f"[BoxCarry] box placed ({self._grasp_mode}"
              f"{', try ' + str(self._retries + 1) if self._retries else ''}) at "
              f"{[round(v, 3) for v in target_pos.cpu().tolist()]}; "
              f"palm gap {gap:.3f} m vs box width {BOX_SIZE[1]:.3f} m "
              f"(sim t={sim_time:.2f}s)", flush=True)

    def _grasp_frame(self, robot: Articulation):
        """Palm-midpoint target position/velocity and the level heading quat."""
        import isaaclab.utils.math as mu

        lw, rw = self._wrist_ids
        wq = robot.data.body_quat_w[0, [lw, rw]]          # (2,4) wxyz
        wp = robot.data.body_pos_w[0, [lw, rw]]           # (2,3)
        palms = wp + mu.quat_apply(wq, self._palm_off)    # palm centers
        target_pos = palms.mean(dim=0)
        target_vel = robot.data.body_lin_vel_w[0, [lw, rw]].mean(dim=0)
        target_quat = mu.yaw_quat(robot.data.root_quat_w[0].unsqueeze(0))[0]
        return target_pos, target_vel, target_quat

    def pre_physics_step(
        self, scene: InteractiveScene, robot: Articulation, dt: float, sim_time: float
    ) -> None:
        import torch
        import isaaclab.utils.math as mu

        if self._trigger is None:
            return
        box = scene.rigid_objects["box"]

        if not self._attached:
            self._check += 1
            if self._check % 100 != 0 or not os.path.exists(self._trigger):
                return
            ids, names = robot.find_bodies(
                ["left_wrist_yaw_link", "right_wrist_yaw_link"], preserve_order=True
            )
            self._wrist_ids = ids
            # Palm center sits ~7 cm along the hand's forward (+x) axis from
            # the wrist_yaw body origin (palm fixed-joint offset + half palm).
            self._palm_off = torch.tensor(
                [[0.07, 0.0, 0.0], [0.07, 0.0, 0.0]], device=robot.device
            )
            self._place_box(robot, box, sim_time)
            self._attached = True
            return

        if self._grasp_mode == "clamp":
            # Physical hold — no external forces. Verify seating (re-place on
            # a slipped insert), then hand the squeeze-2 trigger to the arms.
            self._mon += 1
            if not self._seated and self._mon % 100 == 0 \
                    and sim_time - self._attach_t > 1.5:
                bz = box.data.root_pos_w[0, 2].item()
                if bz > self._place_z - 0.10:
                    self._seated = True
                    if self._squeeze2_file:
                        open(self._squeeze2_file, "w").close()
                    print(f"[BoxCarry] SEATED (z={bz:.3f}) — preload squeeze "
                          f"triggered (sim t={sim_time:.2f}s)", flush=True)
                elif self._retries < 5:
                    self._retries += 1
                    self._place_box(robot, box, sim_time)
                else:
                    self._seated = True  # give up; telemetry will show DROPPED
                    print("[BoxCarry] seating FAILED after 5 retries", flush=True)
            if self._mon % 400 == 0:
                import isaaclab.utils.math as mu
                target_pos, _, _ = self._grasp_frame(robot)
                lw, rw = self._wrist_ids
                palms = robot.data.body_pos_w[0, [lw, rw]] + mu.quat_apply(
                    robot.data.body_quat_w[0, [lw, rw]], self._palm_off)
                gap = (palms[0] - palms[1]).norm().item()
                bp = box.data.root_pos_w[0]
                horiz = (bp[:2] - target_pos[:2]).norm().item()
                state = "DROPPED" if bp[2].item() < 0.30 else "held"
                # has_external_wrench is set by IsaacLab whenever ANY external
                # force/torque is registered on the asset — printing it proves
                # at runtime that the clamp hold uses no virtual forces.
                print(f"[BoxCarry] {state}: box z={bp[2].item():.3f} "
                      f"palm-offset={horiz:.3f} palm-gap={gap:.3f} "
                      f"ext-wrench={box.has_external_wrench} "
                      f"(sim t={sim_time:.2f}s)", flush=True)
            return

        target_pos, target_vel, target_quat = self._grasp_frame(robot)
        bp = box.data.root_pos_w[0]
        bq = box.data.root_quat_w[0]
        bv = box.data.root_lin_vel_w[0]
        bw = box.data.root_ang_vel_w[0]

        force = self._kp * (target_pos - bp) - self._kd * (bv - target_vel)
        fn = force.norm()
        if fn > self._fmax:
            force = force * (self._fmax / fn)
        # Orientation spring toward the level heading frame (small-angle form,
        # same convention as the pelvis ElasticBand).
        q_err = mu.quat_mul(target_quat.unsqueeze(0),
                            mu.quat_conjugate(bq.unsqueeze(0)))[0]
        rot_vec = 2.0 * torch.sign(q_err[0]) * q_err[1:4]
        torque = self._kp_ang * rot_vec - self._kd_ang * (bw - robot.data.root_ang_vel_w[0])

        box.set_external_force_and_torque(
            force.view(1, 1, 3), torque.view(1, 1, 3), is_global=True
        )
        # Reaction on the wrists: the arms feel the carried load (incl. the
        # box's weight flowing through the grasp), half on each hand.
        reaction = (-0.5 * force).view(1, 1, 3).repeat(1, 2, 1)
        robot.set_external_force_and_torque(
            reaction, torch.zeros_like(reaction),
            body_ids=self._wrist_ids, is_global=True,
        )
        self._mon += 1
        if self._mon % 400 == 0:
            print(f"[BoxCarry] spring hold: box z={bp[2].item():.3f} "
                  f"|F|={force.norm().item():.0f}N (weight {BOX_MASS * 9.81:.0f}N) "
                  f"target z={target_pos[2].item():.3f} (sim t={sim_time:.2f}s)",
                  flush=True)

    def compute_rewards(
        self, scene: InteractiveScene, robot: Articulation
    ) -> dict[str, torch.Tensor]:
        import torch

        box = scene.rigid_objects["box"]
        lift = box.data.root_pos_w[:, 2] - BOX_SIZE[2] / 2
        return {"box_height": torch.clamp(lift, min=0.0)}

    def check_termination(
        self, scene: InteractiveScene, robot: Articulation
    ) -> torch.Tensor | None:
        return None
