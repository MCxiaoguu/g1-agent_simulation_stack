"""Pick-and-place red block task.

Scene: warehouse environment + 6cm red cube on the floor.
Domain randomization: block position randomized ±5cm on reset.
Reward: block_lifted (z-height of block above initial position).
Termination: none (runs indefinitely).
"""

from __future__ import annotations

from typing import TYPE_CHECKING

import isaaclab.envs.mdp as mdp
import isaaclab.sim as sim_utils
from isaaclab.assets import AssetBaseCfg, RigidObjectCfg
from isaaclab.managers import EventTermCfg, SceneEntityCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sim.spawners.from_files.from_files_cfg import UsdFileCfg
from isaaclab.utils import configclass
from isaaclab.utils.assets import ISAAC_NUCLEUS_DIR

from scene.task import Task

if TYPE_CHECKING:
    import torch
    from isaaclab.assets import Articulation
    from isaaclab.scene import InteractiveScene


@configclass
class PickRedBlockSceneCfg(InteractiveSceneCfg):
    warehouse = AssetBaseCfg(
        prim_path="/World/Warehouse",
        spawn=UsdFileCfg(
            usd_path=f"{ISAAC_NUCLEUS_DIR}/Environments/Simple_Warehouse/warehouse.usd",
        ),
    )
    block = RigidObjectCfg(
        prim_path="/World/envs/env_.*/Block",
        init_state=RigidObjectCfg.InitialStateCfg(pos=(1.0, 0.0, 0.05)),
        spawn=sim_utils.CuboidCfg(
            size=(0.06, 0.06, 0.06),
            rigid_props=sim_utils.RigidBodyPropertiesCfg(
                disable_gravity=False,
            ),
            mass_props=sim_utils.MassPropertiesCfg(mass=0.2),
            collision_props=sim_utils.CollisionPropertiesCfg(),
            visual_material=sim_utils.PreviewSurfaceCfg(
                diffuse_color=(1.0, 0.0, 0.0),
            ),
        ),
    )
    light = AssetBaseCfg(
        prim_path="/World/light",
        spawn=sim_utils.DomeLightCfg(color=(0.75, 0.75, 0.75), intensity=3000.0),
    )


@configclass
class PickRedBlockEventsCfg:
    reset_block = EventTermCfg(
        func=mdp.reset_root_state_uniform,
        mode="reset",
        params={
            "pose_range": {"x": (-1, 1), "y": (-1, 1)},
            "velocity_range": {},
            "asset_cfg": SceneEntityCfg("block"),
        },
    )


class PickRedBlock(Task):
    robot_start_position = (0.0, 0.0, 0.76)
    scene_cfg = PickRedBlockSceneCfg(num_envs=1, env_spacing=2.5)
    events_cfg = PickRedBlockEventsCfg()
    reward_weights = {"block_lifted": 1.0}

    def compute_rewards(
        self, scene: InteractiveScene, robot: Articulation
    ) -> dict[str, torch.Tensor]:
        import torch

        block = scene.rigid_objects["block"]
        initial_height = 0.05
        lift = block.data.root_pos_w[:, 2] - initial_height
        return {"block_lifted": torch.clamp(lift, min=0.0)}

    def check_termination(
        self, scene: InteractiveScene, robot: Articulation
    ) -> torch.Tensor | None:
        return None
