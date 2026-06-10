"""One-shot probe: why does ROS2RtxLidarHelper's HasAPI(IsaacRtxLidarSensorAPI) assert?"""
import argparse

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args([])
args.headless = True
args.enable_cameras = True
app = AppLauncher(args).app

from isaacsim.core.utils.extensions import enable_extension

enable_extension("isaacsim.ros2.bridge")
for _ in range(8):
    app.update()

from pxr import Gf, Plug, Usd, UsdGeom
import omni.kit.commands
import omni.usd

print("PLUGIN omni.isaac.IsaacSensorSchema:",
      Plug.Registry().GetPluginWithName("omni.isaac.IsaacSensorSchema"), flush=True)

try:
    import omni.isaac.IsaacSensorSchema as S
    print("python module import OK:", S, flush=True)
except Exception as e:
    print("python module import FAIL:", e, flush=True)

import isaaclab.sim as sim_utils
from isaaclab.sim import SimulationCfg, SimulationContext
sim = SimulationContext(SimulationCfg(dt=1.0 / 200.0, device="cpu"))
sim.reset()

ok, sensor = omni.kit.commands.execute(
    "IsaacSensorCreateRtxLidar", path="/mid360", parent="/World",
    config="Mid360", translation=Gf.Vec3d(0, 0, 1), orientation=Gf.Quatd(1, 0, 0, 0))
print("create ok:", ok, "prim:", sensor.GetPath() if sensor else None, flush=True)
stage = omni.usd.get_context().get_stage()
prim = stage.GetPrimAtPath(str(sensor.GetPath()))
print("type:", prim.GetTypeName(), "IsA Camera:", prim.IsA(UsdGeom.Camera), flush=True)
print("applied schemas:", prim.GetAppliedSchemas(), flush=True)
try:
    import omni.isaac.IsaacSensorSchema as S
    print("HasAPI:", prim.HasAPI(S.IsaacRtxLidarSensorAPI), flush=True)
except Exception as e:
    print("HasAPI EXC:", e, flush=True)

print("--- after enabling isaacsim.robot.schema ---", flush=True)
enable_extension("isaacsim.robot.schema")
for _ in range(4):
    app.update()
print("PLUGIN now:", Plug.Registry().GetPluginWithName("omni.isaac.IsaacSensorSchema"), flush=True)
try:
    import omni.isaac.IsaacSensorSchema as S
    print("HasAPI now:", prim.HasAPI(S.IsaacRtxLidarSensorAPI), flush=True)
except Exception as e:
    print("HasAPI EXC now:", e, flush=True)
app.close()
