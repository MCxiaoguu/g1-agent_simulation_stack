"""G1-D ArticulationCfg — wheeled base + lift + torso + arms + dex3 hands."""

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets.articulation import ArticulationCfg


# Chassis / lift kinematic constants (from g1_d.urdf):
#   wheels: y=±0.2031 → wheel_base = 0.4062 m
#   wheel radius: not directly in URDF; 0.10 m is a reasonable G1-D estimate
#     consistent with v_max=1.5 m/s and joint limit velocity=100 rad/s.
#   lift joints: LZ_mt + LZ_it prismatic on z, each ±0.21 m, max v=0.05 m/s.
# wheel_radius from URDF wheel link inertia: iyy = 0.5*m*r² → r ≈ 0.061 m
G1D_WHEEL_RADIUS = 0.061
G1D_WHEEL_BASE = 0.4062
G1D_WHEEL_JOINT_LEFT = "Left_Wheel_Joint"
G1D_WHEEL_JOINT_RIGHT = "Right_Wheel_Joint"
G1D_LIFT_JOINTS = ("LZ_mt_Joint", "LZ_it_Joint")


# Canonical motor_cmd / motor_state slot layout, matching Unitree's official
# G1DJointIndex enum (see G1-D SDK developer docs, "Joint Control" page).
#
# G1-D shares G1's 29-slot LowCmd/LowState IDL, but only the waist + arms are
# real motors; leg slots are placeholders (NOTE INVALID for g1d in Unitree's
# enum). None entries are skipped on apply/publish.
#
# Wheels (Left_Wheel_Joint / Right_Wheel_Joint) and lift (LZ_mt_Joint /
# LZ_it_Joint) are NOT in this layout — on real hardware they're driven via
# the AgvClient RPC interface (Move(vx, vy, vyaw) + HeightAdjust(vz)), not
# motor_cmd. The sim mirrors that: a separate DDS topic handles chassis/lift.
#
# Index | mode_pr=0 name       | mode_pr=1 name | URDF joint              | G1-D
# ------+----------------------+----------------+-------------------------+------
#  0-11 | (G1 legs)            |                |                         | --
#  12   | WAIST_YAW            |                | Yaw_Joint               | ✓
#  13   | WAIST_ROLL           | WAIST_A        |                         | --
#  14   | WAIST_PITCH          | WAIST_B        | torso_Joint             | ✓
#  15-21| L_SHOULDER_PITCH..   |                | left_shoulder_pitch_..  | ✓
#  22-28| R_SHOULDER_PITCH..   |                | right_shoulder_pitch_.. | ✓
G1D_CANONICAL_JOINTS: list[str | None] = [
    None, None, None, None, None, None,         # 0-5  legs (invalid for g1d)
    None, None, None, None, None, None,         # 6-11 legs (invalid for g1d)
    "Yaw_Joint",                                # 12   WaistYaw
    None,                                       # 13   WaistRoll (invalid)
    "torso_Joint",                              # 14   WaistPitch
    "left_shoulder_pitch_joint",                # 15
    "left_shoulder_roll_joint",                 # 16
    "left_shoulder_yaw_joint",                  # 17
    "left_elbow_joint",                         # 18
    "left_wrist_roll_joint",                    # 19
    "left_wrist_pitch_joint",                   # 20
    "left_wrist_yaw_joint",                     # 21
    "right_shoulder_pitch_joint",               # 22
    "right_shoulder_roll_joint",                # 23
    "right_shoulder_yaw_joint",                 # 24
    "right_elbow_joint",                        # 25
    "right_wrist_roll_joint",                   # 26
    "right_wrist_pitch_joint",                  # 27
    "right_wrist_yaw_joint",                    # 28
]


G1D_CFG = ArticulationCfg(
    spawn=sim_utils.UsdFileCfg(
        usd_path="PLACEHOLDER",
        activate_contact_sensors=True,
        rigid_props=sim_utils.RigidBodyPropertiesCfg(
            disable_gravity=False,
            retain_accelerations=False,
            linear_damping=0.0,
            angular_damping=0.0,
            max_linear_velocity=1000.0,
            max_angular_velocity=1000.0,
            max_depenetration_velocity=1.0,
        ),
        articulation_props=sim_utils.ArticulationRootPropertiesCfg(
            enabled_self_collisions=False,
            solver_position_iteration_count=8,
            solver_velocity_iteration_count=4,
        ),
    ),
    init_state=ArticulationCfg.InitialStateCfg(
        pos=(0.0, 0.0, 0.1),
        joint_pos={
            "left_shoulder_pitch_joint": 0.0,
            "right_shoulder_pitch_joint": 0.0,
            "left_shoulder_roll_joint": 0.0,
            "right_shoulder_roll_joint": 0.0,
            "left_elbow_joint": 0.0,
            "right_elbow_joint": 0.0,
        },
        joint_vel={".*": 0.0},
    ),
    soft_joint_pos_limit_factor=0.9,
    actuators={
        "base_wheels": ImplicitActuatorCfg(
            joint_names_expr=["Left_Wheel_Joint", "Right_Wheel_Joint"],
            effort_limit_sim=200,    # plenty of headroom for ~1.5 m/s top speed
            stiffness=0.0,
            damping=100.0,           # snappier velocity tracking
        ),
        "base_lift": ImplicitActuatorCfg(
            joint_names_expr=["LZ_mt_Joint", "LZ_it_Joint"],
            effort_limit_sim=500,    # URDF effort limit
            stiffness=10000.0,       # high enough to hold upper-body weight at sub-mm sag
            damping=500.0,
        ),
        "torso": ImplicitActuatorCfg(
            joint_names_expr=["Yaw_Joint", "torso_Joint"],
            effort_limit_sim=200,
            stiffness=150.0,
            damping=10.0,
        ),
        "arms": ImplicitActuatorCfg(
            joint_names_expr=[
                ".*_shoulder_pitch_joint",
                ".*_shoulder_roll_joint",
                ".*_shoulder_yaw_joint",
                ".*_elbow_joint",
                ".*_wrist_roll_joint",
                ".*_wrist_pitch_joint",
                ".*_wrist_yaw_joint",
            ],
            effort_limit_sim=50,
            stiffness=40.0,
            damping=5.0,
        ),
        "hands": ImplicitActuatorCfg(
            joint_names_expr=[
                ".*_hand_thumb_.*_joint",
                ".*_hand_index_.*_joint",
                ".*_hand_middle_.*_joint",
            ],
            effort_limit_sim=5,
            stiffness=3.0,
            damping=0.5,
        ),
    },
)
