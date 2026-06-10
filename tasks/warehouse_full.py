"""Full warehouse free-roam task — for agent/dashboard-driven runs.

Scene: the full warehouse (shelving, pallets, forklift props). The robot
spawns in the open aisle used by the previous nav-stack runs ([-13, 0],
facing +Y) with a red block ahead as a click-to-pose target.
"""

from __future__ import annotations

import isaaclab.sim as sim_utils
from isaaclab.assets import AssetBaseCfg, RigidObjectCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sim.spawners.from_files.from_files_cfg import UsdFileCfg
from isaaclab.utils import configclass
from isaaclab.utils.assets import ISAAC_NUCLEUS_DIR

from scene.task import Task


@configclass
class WarehouseFullSceneCfg(InteractiveSceneCfg):
    warehouse = AssetBaseCfg(
        prim_path="/World/Warehouse",
        spawn=UsdFileCfg(
            usd_path=f"{ISAAC_NUCLEUS_DIR}/Environments/Simple_Warehouse/full_warehouse.usd",
        ),
    )
    block = RigidObjectCfg(
        prim_path="/World/envs/env_.*/Block",
        init_state=RigidObjectCfg.InitialStateCfg(pos=(-13.0, 3.0, 0.05)),
        spawn=sim_utils.CuboidCfg(
            size=(0.06, 0.06, 0.06),
            rigid_props=sim_utils.RigidBodyPropertiesCfg(disable_gravity=False),
            mass_props=sim_utils.MassPropertiesCfg(mass=0.2),
            collision_props=sim_utils.CollisionPropertiesCfg(),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(1.0, 0.0, 0.0)),
        ),
    )
    light = AssetBaseCfg(
        prim_path="/World/light",
        spawn=sim_utils.DomeLightCfg(color=(0.75, 0.75, 0.75), intensity=3000.0),
    )


class WarehouseFull(Task):
    robot_start_position = (-13.0, 0.0, 0.76)
    robot_start_rotation = (0.7071, 0.0, 0.0, 0.7071)  # +90deg about Z: face +Y
    scene_cfg = WarehouseFullSceneCfg(num_envs=1, env_spacing=2.5)
    events_cfg = None
