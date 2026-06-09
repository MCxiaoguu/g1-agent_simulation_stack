"""verify_manipulation.py — behavioral test of the shop articulations: do objects
actually go IN the drawers/locker and get carried, and how do the lever + hinged
locker door move? Assets loaded at origin (no rotation) so geometry is predictable.

  cabinet     : object inside drawer -> open (carried out +Y) -> close (carried back)
  tool chest  : object inside lower drawer -> open/close carry; upper drawer opens too
  storage locker: object rests inside body; hinged door swings open (revolute Z, deg)
  lever       : arm swings about the pivot (revolute X, deg)

Run INSIDE the container:
  /workspace/isaaclab/isaaclab.sh -p /workareas/simulation-platform/verify_manipulation.py
"""

from isaacsim import SimulationApp

sim_app = SimulationApp({"headless": True})

import math
import torch
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import ArticulationCfg, RigidObjectCfg
from isaaclab.scene import InteractiveScene, InteractiveSceneCfg
from isaaclab.sim import SimulationContext, SimulationCfg
import isaaclab.sim as sim_utils
from isaaclab.sim.spawners.from_files.from_files_cfg import UsdFileCfg
from isaaclab.utils import configclass

A = "/workareas/simulation-platform/assets"


def artic(usd, prim, pos, damping, stiffness=0.0):
    return ArticulationCfg(
        prim_path=prim, spawn=UsdFileCfg(usd_path=usd),
        init_state=ArticulationCfg.InitialStateCfg(pos=pos, joint_pos={".*": 0.0}, joint_vel={".*": 0.0}),
        actuators={"j": ImplicitActuatorCfg(joint_names_expr=[".*"], effort_limit=200.0,
                                            velocity_limit=4.0, stiffness=stiffness, damping=damping)},
    )


def cube(prim, pos, color):
    return RigidObjectCfg(
        prim_path=prim, init_state=RigidObjectCfg.InitialStateCfg(pos=pos),
        spawn=sim_utils.CuboidCfg(size=(0.05, 0.05, 0.05),
            rigid_props=sim_utils.RigidBodyPropertiesCfg(disable_gravity=False),
            mass_props=sim_utils.MassPropertiesCfg(mass=0.2),
            collision_props=sim_utils.CollisionPropertiesCfg(),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=color)),
    )


@configclass
class Cfg(InteractiveSceneCfg):
    cabinet = artic(f"{A}/cabinet_task.usd", "/World/envs/env_.*/Cabinet", (0.0, 0.0, 0.0), 8.0)
    chest = artic(f"{A}/toolchest_task.usd", "/World/envs/env_.*/Chest", (2.0, 0.0, 0.0), 8.0)
    locker = artic(f"{A}/locker_task.usd", "/World/envs/env_.*/Locker", (4.0, 0.0, 0.0), 3.0)
    lever = artic(f"{A}/lever_task.usd", "/World/envs/env_.*/Lever", (6.0, 0.0, 0.0), 4.0, stiffness=25.0)
    cab_cube = cube("/World/envs/env_.*/CabCube", (0.0, 0.0, 0.30), (0.9, 0.2, 0.2))
    chest_cube = cube("/World/envs/env_.*/ChestCube", (2.0, 0.0, 0.22), (0.2, 0.9, 0.2))
    locker_cube = cube("/World/envs/env_.*/LockerCube", (4.0, 0.0, 0.20), (0.2, 0.4, 0.9))


sim = SimulationContext(SimulationCfg(dt=1.0 / 60.0, device="cpu"))
scene = InteractiveScene(Cfg(num_envs=1, env_spacing=10.0))
sim.reset()


def step(n, drive=None):
    for _ in range(n):
        if drive:
            for name, vel in drive.items():
                art = scene.articulations[name]
                art.set_joint_velocity_target(torch.full((1, art.num_joints), float(vel)))
                art.write_data_to_sim()
        sim.step(); scene.update(sim.get_physics_dt())


def opos(name):
    p = scene.rigid_objects[name].data.root_pos_w[0]
    return float(p[0]), float(p[1]), float(p[2])


def jpos(name):
    return [round(float(v), 3) for v in scene.articulations[name].data.joint_pos[0]]


# settle: objects fall onto the drawer/locker floors (containers closed)
step(120)
print("\n==================== MANIPULATION TEST ====================")
print("-- objects rest INSIDE their (closed) containers --")
for nm, host in [("cab_cube", "cabinet drawer"), ("chest_cube", "chest drawer1"), ("locker_cube", "locker body")]:
    x, y, z = opos(nm)
    print(f"  [{'PASS' if z > 0.04 else 'FAIL'}] {nm} in {host}: pos=({x:.2f},{y:.2f},{z:.2f})  (resting, z>floor)")

lever_rest = math.degrees(scene.articulations['lever'].data.joint_pos[0, 0].item())
print(f"  [{'PASS' if abs(lever_rest) < 15 else 'FAIL'}] lever at rest = {lever_rest:+.1f} deg "
      f"(holds ~horizontal with stiffness; was flopping to -60)")

cab0 = opos("cab_cube"); che0 = opos("chest_cube"); lok0 = opos("locker_cube")

# OPEN everything
step(180, drive={"cabinet": 1.0, "chest": 1.0, "locker": 2.0, "lever": 2.0})
print("\n-- after OPENING (drive all) --")
print(f"  cabinet drawer joint = {jpos('cabinet')} m   | cab_cube dY = {opos('cab_cube')[1]-cab0[1]:+.3f} (carried out)")
print(f"  chest drawer joints  = {jpos('chest')} m   | chest_cube dY = {opos('chest_cube')[1]-che0[1]:+.3f} (carried out)")
ldeg = math.degrees(scene.articulations['locker'].data.joint_pos[0, 0].item())
vdeg = math.degrees(scene.articulations['lever'].data.joint_pos[0, 0].item())
print(f"  locker hinge angle   = {ldeg:+.1f} deg (door swings open about its vertical edge)")
print(f"  lever angle          = {vdeg:+.1f} deg (arm swings about the pivot)")
lx, ly, lz = opos("locker_cube")
print(f"  locker_cube stays in body: ({lx:.2f},{ly:.2f},{lz:.2f})  dParent={lx-lok0[0]:+.3f},{ly-lok0[1]:+.3f}")

# CLOSE the drawers — objects carried back in
step(200, drive={"cabinet": -1.0, "chest": -1.0, "locker": -2.0, "lever": -2.0})
print("\n-- after CLOSING drawers / returning lever+door --")
print(f"  cabinet drawer = {jpos('cabinet')} m | cab_cube back dY = {opos('cab_cube')[1]-cab0[1]:+.3f}")
print(f"  chest drawer   = {jpos('chest')} m | chest_cube back dY = {opos('chest_cube')[1]-che0[1]:+.3f}")
print(f"  locker hinge   = {math.degrees(scene.articulations['locker'].data.joint_pos[0,0].item()):+.1f} deg")
print(f"  lever          = {math.degrees(scene.articulations['lever'].data.joint_pos[0,0].item()):+.1f} deg")
print("==========================================================")
sim_app.close()
