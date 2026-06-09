"""CNC shop task environment: warehouse + Haas VF-2 + articulated door + articulated drawer + G1.

Hand-off environment for the robot team. The two interactive assets are proper
MANAGED articulations (ArticulationCfg), so their joint state is queryable from
task code (rewards / termination) and they actuate under the GPU serve pipeline:

  - CNCDoor    : 1-DOF prismatic side-sliding guard (joint "doorSlide")
  - ToolCabinet: 1-DOF prismatic pull-out drawer    (joint "DrawerJoint")

Both are configured PASSIVE (stiffness 0, light damping) so the robot opens them
by pushing — not by a motor. The Haas VF-2 is a static prop (its CAD doors are
fused = not riggable).

Run:  serve --config configs/scenes/serve_g1.yaml --task tasks.open_cnc_door.OpenCNCDoor
"""

from __future__ import annotations

from typing import TYPE_CHECKING

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import ArticulationCfg, AssetBaseCfg, RigidObjectCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sim.spawners.from_files.from_files_cfg import UsdFileCfg
from isaaclab.utils import configclass
from isaaclab.utils.assets import ISAAC_NUCLEUS_DIR

from scene.task import Task

if TYPE_CHECKING:
    from isaaclab.assets import Articulation
    from isaaclab.scene import InteractiveScene


MACHINE_USD = "/workareas/simulation-platform/assets/cnc_task.usd"
DOOR_USD = "/workareas/simulation-platform/assets/door_clean_task.usd"
CABINET_USD = "/workareas/simulation-platform/assets/cabinet_task.usd"
LOCKER_USD = "/workareas/simulation-platform/assets/locker_task.usd"
TOOLCHEST_USD = "/workareas/simulation-platform/assets/toolchest_task.usd"
LEVER_USD = "/workareas/simulation-platform/assets/lever_task.usd"
WORKBENCH_USD = "/workareas/simulation-platform/assets/workbench_task.usd"


@configclass
class OpenCNCDoorSceneCfg(InteractiveSceneCfg):
    # --- static scenery -------------------------------------------------------
    warehouse = AssetBaseCfg(
        prim_path="/World/Warehouse",
        spawn=UsdFileCfg(
            usd_path=f"{ISAAC_NUCLEUS_DIR}/Environments/Simple_Warehouse/warehouse.usd",
        ),
    )
    cnc_machine = AssetBaseCfg(
        prim_path="/World/CNCMachine",
        init_state=AssetBaseCfg.InitialStateCfg(pos=(3.0, 0.0, 0.0)),
        spawn=UsdFileCfg(usd_path=MACHINE_USD),
    )
    light = AssetBaseCfg(
        prim_path="/World/light",
        spawn=sim_utils.DomeLightCfg(color=(0.75, 0.75, 0.75), intensity=3000.0),
    )

    # --- interactive articulation: side-sliding enclosure door ----------------
    # native size (~2.5 m). rot = Z+90 to face the robot; the X slide axis rotates
    # with it, so it slides horizontally along world Y. joint starts closed (0).
    cnc_door = ArticulationCfg(
        prim_path="/World/envs/env_.*/CNCDoor",
        spawn=sim_utils.UsdFileCfg(
            usd_path=DOOR_USD,
            activate_contact_sensors=False,
            rigid_props=sim_utils.RigidBodyPropertiesCfg(
                disable_gravity=False,
                max_depenetration_velocity=5.0,
            ),
            articulation_props=sim_utils.ArticulationRootPropertiesCfg(
                enabled_self_collisions=False,
                solver_position_iteration_count=8,
                solver_velocity_iteration_count=0,
            ),
        ),
        init_state=ArticulationCfg.InitialStateCfg(
            pos=(1.7, 0.0, 0.0),              # clean sliding guard in front of machine face (x=1.84); slides along world Y
            rot=(0.7071, 0.0, 0.0, 0.7071),
            joint_pos={".*": 0.0},
            joint_vel={".*": 0.0},
        ),
        actuators={
            # passive pure-push (stiffness 0, light damping) — clean rig has no
            # spawn penetration/snap, so it stays put yet the robot slides it.
            "slide": ImplicitActuatorCfg(
                joint_names_expr=[".*"],
                effort_limit=200.0,
                velocity_limit=2.0,
                stiffness=0.0,
                damping=8.0,
            ),
        },
    )

    # --- interactive articulation: pull-out tool drawer -----------------------
    # Own zone: moved across the central aisle to the -x side, ~5.5 m from the CNC
    # cell, opposite the robot. rot = Z-90 so the drawer front (+Y local) faces +X
    # toward the room centre (the natural approach). Z-only rotation keeps it on
    # the floor; the prismatic axis rotates with it, so the drawer pulls out +X.
    tool_cabinet = ArticulationCfg(
        prim_path="/World/envs/env_.*/ToolCabinet",
        spawn=sim_utils.UsdFileCfg(
            usd_path=CABINET_USD,
            activate_contact_sensors=False,
            rigid_props=sim_utils.RigidBodyPropertiesCfg(
                disable_gravity=False,
                max_depenetration_velocity=5.0,
            ),
            articulation_props=sim_utils.ArticulationRootPropertiesCfg(
                enabled_self_collisions=False,
                solver_position_iteration_count=8,
                solver_velocity_iteration_count=0,
            ),
        ),
        init_state=ArticulationCfg.InitialStateCfg(
            pos=(-3.5, 0.0, 0.0),             # own zone, -x side of the room (was (1.0,-1.3,0.0))
            rot=(0.7071, 0.0, 0.0, -0.7071),  # Z-90: drawer front faces +X (room centre)
            joint_pos={".*": 0.0},
            joint_vel={".*": 0.0},
        ),
        actuators={
            "slide": ImplicitActuatorCfg(
                joint_names_expr=[".*"],
                effort_limit=200.0,
                velocity_limit=2.0,
                stiffness=0.0,
                damping=8.0,
            ),
        },
    )

    # ===== additional interactive shop articulations =====================
    # hinged storage locker (revolute door, 1 DOF). -x storage row, faces +X.
    storage_locker = ArticulationCfg(
        prim_path="/World/envs/env_.*/StorageLocker",
        spawn=sim_utils.UsdFileCfg(
            usd_path=LOCKER_USD,
            activate_contact_sensors=False,
            rigid_props=sim_utils.RigidBodyPropertiesCfg(
                disable_gravity=False, max_depenetration_velocity=5.0),
            articulation_props=sim_utils.ArticulationRootPropertiesCfg(
                enabled_self_collisions=False,
                solver_position_iteration_count=8,
                solver_velocity_iteration_count=0),
        ),
        init_state=ArticulationCfg.InitialStateCfg(
            pos=(-3.5, -1.3, 0.0),
            rot=(0.7071, 0.0, 0.0, -0.7071),
            joint_pos={".*": 0.0}, joint_vel={".*": 0.0}),
        actuators={"hinge": ImplicitActuatorCfg(
            joint_names_expr=[".*"], effort_limit=100.0, velocity_limit=5.0,
            stiffness=0.0, damping=3.0)},
    )

    # 2-drawer rolling tool chest (2 prismatic DOF). -x storage row, faces +X.
    tool_chest = ArticulationCfg(
        prim_path="/World/envs/env_.*/ToolChest",
        spawn=sim_utils.UsdFileCfg(
            usd_path=TOOLCHEST_USD,
            activate_contact_sensors=False,
            rigid_props=sim_utils.RigidBodyPropertiesCfg(
                disable_gravity=False, max_depenetration_velocity=5.0),
            articulation_props=sim_utils.ArticulationRootPropertiesCfg(
                enabled_self_collisions=False,
                solver_position_iteration_count=8,
                solver_velocity_iteration_count=0),
        ),
        init_state=ArticulationCfg.InitialStateCfg(
            pos=(-3.5, 1.3, 0.0),
            rot=(0.7071, 0.0, 0.0, -0.7071),
            joint_pos={".*": 0.0}, joint_vel={".*": 0.0}),
        actuators={"drawers": ImplicitActuatorCfg(
            joint_names_expr=[".*"], effort_limit=200.0, velocity_limit=2.0,
            stiffness=0.0, damping=8.0)},
    )

    # wall lever / valve handle (revolute, 1 DOF) the robot can flip
    shop_lever = ArticulationCfg(
        prim_path="/World/envs/env_.*/ShopLever",
        spawn=sim_utils.UsdFileCfg(
            usd_path=LEVER_USD,
            activate_contact_sensors=False,
            rigid_props=sim_utils.RigidBodyPropertiesCfg(
                disable_gravity=False, max_depenetration_velocity=5.0),
            articulation_props=sim_utils.ArticulationRootPropertiesCfg(
                enabled_self_collisions=False,
                solver_position_iteration_count=8,
                solver_velocity_iteration_count=0),
        ),
        init_state=ArticulationCfg.InitialStateCfg(
            pos=(-1.3, 1.6, 0.0),
            joint_pos={".*": 0.0}, joint_vel={".*": 0.0}),
        actuators={"lever": ImplicitActuatorCfg(
            joint_names_expr=[".*"], effort_limit=100.0, velocity_limit=5.0,
            stiffness=25.0, damping=4.0)},  # holds horizontal vs gravity; robot back-drives it
    )

    # ===== static staging surface + loose pick-and-place objects ==========
    workbench = AssetBaseCfg(
        prim_path="/World/Workbench",
        init_state=AssetBaseCfg.InitialStateCfg(pos=(-1.3, 0.0, 0.0)),
        spawn=UsdFileCfg(usd_path=WORKBENCH_USD),
    )
    crate = RigidObjectCfg(
        prim_path="/World/envs/env_.*/Crate",
        init_state=RigidObjectCfg.InitialStateCfg(pos=(-1.5, 0.0, 0.97)),
        spawn=sim_utils.CuboidCfg(
            size=(0.08, 0.08, 0.08),
            rigid_props=sim_utils.RigidBodyPropertiesCfg(disable_gravity=False),
            mass_props=sim_utils.MassPropertiesCfg(mass=0.3),
            collision_props=sim_utils.CollisionPropertiesCfg(),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.55, 0.35, 0.15)),
        ),
    )
    billet = RigidObjectCfg(
        prim_path="/World/envs/env_.*/Billet",
        init_state=RigidObjectCfg.InitialStateCfg(pos=(-1.15, 0.15, 0.99)),
        spawn=sim_utils.CylinderCfg(
            radius=0.03, height=0.12,
            rigid_props=sim_utils.RigidBodyPropertiesCfg(disable_gravity=False),
            mass_props=sim_utils.MassPropertiesCfg(mass=0.4),
            collision_props=sim_utils.CollisionPropertiesCfg(),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.7, 0.7, 0.75)),
        ),
    )
    work_cube = RigidObjectCfg(
        prim_path="/World/envs/env_.*/WorkCube",
        init_state=RigidObjectCfg.InitialStateCfg(pos=(-1.0, -0.12, 0.96)),
        spawn=sim_utils.CuboidCfg(
            size=(0.06, 0.06, 0.06),
            rigid_props=sim_utils.RigidBodyPropertiesCfg(disable_gravity=False),
            mass_props=sim_utils.MassPropertiesCfg(mass=0.2),
            collision_props=sim_utils.CollisionPropertiesCfg(),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.9, 0.75, 0.1)),
        ),
    )
    ball = RigidObjectCfg(
        prim_path="/World/envs/env_.*/Ball",
        init_state=RigidObjectCfg.InitialStateCfg(pos=(0.2, 0.5, 0.05)),
        spawn=sim_utils.SphereCfg(
            radius=0.035,
            rigid_props=sim_utils.RigidBodyPropertiesCfg(disable_gravity=False),
            mass_props=sim_utils.MassPropertiesCfg(mass=0.15),
            collision_props=sim_utils.CollisionPropertiesCfg(),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.2, 0.4, 0.8)),
        ),
    )


class OpenCNCDoor(Task):
    robot_start_position = (0.5, 0.0, 0.85)
    scene_cfg = OpenCNCDoorSceneCfg(num_envs=1, env_spacing=2.5)
    events_cfg = None
    reward_weights = {}

    def compute_rewards(self, scene: "InteractiveScene", robot: "Articulation"):
        # Left to the robot team. The joints are queryable, e.g.:
        #   door_open   = scene.articulations["cnc_door"].data.joint_pos[:, 0]
        #   drawer_open = scene.articulations["tool_cabinet"].data.joint_pos[:, 0]
        # then e.g. return {"door_opened": torch.clamp(door_open, min=0.0)}
        # (and add "door_opened" to reward_weights above).
        return {}

    def check_termination(self, scene: "InteractiveScene", robot: "Articulation"):
        # Left to the robot team. Example success: door_open > 0.8 (m).
        return None
