"""verify_scene.py — confirm every interactive asset in the OpenCNCDoor scene
registers as a managed articulation / rigid object, and measure grounding
(bottom-of-bounding-box z, should be ~0). Builds the scene the same way serve
does (InteractiveScene(scene_cfg)) and introspects it — no robot, no streaming.

Run INSIDE the container:
  /workspace/isaaclab/isaaclab.sh -p /workareas/simulation-platform/verify_scene.py
"""

import sys

from isaaclab.app import AppLauncher

app_launcher = AppLauncher(headless=True)
simulation_app = app_launcher.app

import omni.usd
from pxr import Usd, UsdGeom
from isaaclab.sim import SimulationCfg, SimulationContext
from isaaclab.scene import InteractiveScene

sys.path.insert(0, "/workareas/simulation-platform")
sys.path.insert(0, "/workareas/simulation-platform/tasks")
from tasks.open_cnc_door import OpenCNCDoorSceneCfg

sim = SimulationContext(SimulationCfg(dt=1.0 / 60.0))
scene = InteractiveScene(OpenCNCDoorSceneCfg(num_envs=1, env_spacing=2.5))
sim.reset()

print("\n=== ARTICULATIONS REGISTERED ===")
for name, art in scene.articulations.items():
    print(f"  {name}: num_joints={art.num_joints}  joints={list(art.joint_names)}")

print("\n=== RIGID OBJECTS REGISTERED ===")
for name in scene.rigid_objects:
    print(f"  {name}")

print("\n=== GROUNDING (world bbox z; bottom ~0, objects rest on bench ~0.91) ===")
stage = omni.usd.get_context().get_stage()
cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
paths = [
    "/World/envs/env_0/CNCDoor", "/World/envs/env_0/ToolCabinet",
    "/World/envs/env_0/StorageLocker", "/World/envs/env_0/ToolChest",
    "/World/envs/env_0/ShopLever", "/World/Workbench",
    "/World/envs/env_0/Crate", "/World/envs/env_0/Billet",
    "/World/envs/env_0/WorkCube", "/World/envs/env_0/Ball",
]
for path in paths:
    prim = stage.GetPrimAtPath(path)
    if not prim or not prim.IsValid():
        print(f"  {path}: NOT FOUND")
        continue
    rng = cache.ComputeWorldBound(prim).ComputeAlignedRange()
    zmin, zmax = rng.GetMin()[2], rng.GetMax()[2]
    flag = "  <-- BELOW FLOOR" if zmin < -0.05 else ("  <-- floating" if zmin > 0.20 else "  ok")
    print(f"  {path.split('/')[-1]:14s}: z {zmin:+.3f} -> {zmax:+.3f}{flag}")

simulation_app.close()
