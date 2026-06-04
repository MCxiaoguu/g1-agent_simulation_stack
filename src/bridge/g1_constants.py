"""G1 constants ported from lerobot/robots/unitree_g1/g1_utils.py (Apache-2.0)."""

from enum import IntEnum

NUM_MOTORS = 29

# ZMQ ports — must match run_g1_server.py on the real robot
LOWCMD_PORT = 6000
LOWSTATE_PORT = 6001

# DDS topic names — must match unitree SDK conventions
kTopicLowCommand = "rt/lowcmd"
kTopicLowState = "rt/lowstate"
kTopicDex3LeftCommand = "rt/dex3/left/cmd"
kTopicDex3RightCommand = "rt/dex3/right/cmd"
kTopicDex3LeftState = "rt/dex3/left/state"
kTopicDex3RightState = "rt/dex3/right/state"

# AGV (chassis + lift) control — G1-D's AgvClient::Move / HeightAdjust.
# Matches Unitree's official spec at:
#   unitree_sdk2/include/unitree/robot/g1/agv/g1_agv_{api,client}.hpp
# Service name "agv" -> DDS topics rt/api/agv/{request,response}
kTopicAgvRequest = "rt/api/agv/request"
kAgvServiceName = "agv"
kAgvApiVersion = "1.0.0.1"

# Official API IDs from g1_agv_api.hpp
kApiIdAgvMove = 1001            # JSON: {"vx": float, "vy": float, "vyaw": float}
                                #   vx in [-1.5, 1.5] m/s
                                #   vy ignored (not supported)
                                #   vyaw in [-0.6, 0.6] rad/s
kApiIdAgvHeightAdjust = 1002    # JSON: {"data": float}
                                #   data in [-1.0, 1.0], normalized
                                #   column velocity = data * 0.0765 m/s (76.5 mm/s max)

# AGV mechanical limits (from g1_agv_client.hpp docstrings).
kAgvMaxLinearVel = 1.5          # m/s
kAgvMaxAngularVel = 0.6         # rad/s
kAgvMaxColumnVel = 0.0765       # m/s (76.5 mm/s)


class G1_29_JointIndex(IntEnum):
    kLeftHipPitch = 0
    kLeftHipRoll = 1
    kLeftHipYaw = 2
    kLeftKnee = 3
    kLeftAnklePitch = 4
    kLeftAnkleRoll = 5
    kRightHipPitch = 6
    kRightHipRoll = 7
    kRightHipYaw = 8
    kRightKnee = 9
    kRightAnklePitch = 10
    kRightAnkleRoll = 11
    kWaistYaw = 12
    kWaistRoll = 13
    kWaistPitch = 14
    kLeftShoulderPitch = 15
    kLeftShoulderRoll = 16
    kLeftShoulderYaw = 17
    kLeftElbow = 18
    kLeftWristRoll = 19
    kLeftWristPitch = 20
    kLeftWristYaw = 21
    kRightShoulderPitch = 22
    kRightShoulderRoll = 23
    kRightShoulderYaw = 24
    kRightElbow = 25
    kRightWristRoll = 26
    kRightWristPitch = 27
    kRightWristYaw = 28


# 29-DoF G1 joint NAMES in canonical wire order (== G1_29_JointIndex above).
# This is the order SONIC packs body_q/body_dq/last_action in `G1Env/env_state_act`
# and the order the agent's sonic_state_bridge maps onto sensor_msgs/JointState
# (NVlabs/GR00T-WholeBodyControl g1_29dof.xml + robot_parameters.hpp G1JointIndex,
# verified identical to the agent's G1_JOINT_NAMES). The SONIC sim publishes body_q
# in THIS order; absent joints in the sim USD are reported as 0.0.
G1_29_JOINT_NAMES: list[str] = [
    "left_hip_pitch_joint",       # 0
    "left_hip_roll_joint",        # 1
    "left_hip_yaw_joint",         # 2
    "left_knee_joint",            # 3
    "left_ankle_pitch_joint",     # 4
    "left_ankle_roll_joint",      # 5
    "right_hip_pitch_joint",      # 6
    "right_hip_roll_joint",       # 7
    "right_hip_yaw_joint",        # 8
    "right_knee_joint",           # 9
    "right_ankle_pitch_joint",    # 10
    "right_ankle_roll_joint",     # 11
    "waist_yaw_joint",            # 12
    "waist_roll_joint",           # 13
    "waist_pitch_joint",          # 14
    "left_shoulder_pitch_joint",  # 15
    "left_shoulder_roll_joint",   # 16
    "left_shoulder_yaw_joint",    # 17
    "left_elbow_joint",           # 18
    "left_wrist_roll_joint",      # 19
    "left_wrist_pitch_joint",     # 20
    "left_wrist_yaw_joint",       # 21
    "right_shoulder_pitch_joint", # 22
    "right_shoulder_roll_joint",  # 23
    "right_shoulder_yaw_joint",   # 24
    "right_elbow_joint",          # 25
    "right_wrist_roll_joint",     # 26
    "right_wrist_pitch_joint",    # 27
    "right_wrist_yaw_joint",      # 28
]


class Dex3LeftJointIndex(IntEnum):
    kLeftHandThumb0 = 0
    kLeftHandThumb1 = 1
    kLeftHandThumb2 = 2
    kLeftHandMiddle0 = 3
    kLeftHandMiddle1 = 4
    kLeftHandIndex0 = 5
    kLeftHandIndex1 = 6


class Dex3RightJointIndex(IntEnum):
    kRightHandThumb0 = 0
    kRightHandThumb1 = 1
    kRightHandThumb2 = 2
    kRightHandIndex0 = 3
    kRightHandIndex1 = 4
    kRightHandMiddle0 = 5
    kRightHandMiddle1 = 6


def build_hand_state(joint_pos, joint_vel, joint_torque, isaac_indices):
    """Dex3 hand-state list (7 motors) for the :6001 lowstate JSON.

    lerobot connects with dex3=True and its UnitreeG1.connect() blocks 10s then raises
    TimeoutError if left/right_hand_state are absent. The standard g1.usd has no finger
    joints, so pass isaac_indices=None to emit 7 zero motors (presence alone satisfies
    connect()). A future g1-with-dex3 USD passes the 7 Isaac finger-joint indices to
    report real finger state.
    """
    if not isaac_indices:
        return [{"q": 0.0, "dq": 0.0, "tau_est": 0.0} for _ in range(7)]
    out = []
    for ii in isaac_indices:
        out.append(
            {
                "q": float(joint_pos[ii]),
                "dq": float(joint_vel[ii]) if joint_vel and ii < len(joint_vel) else 0.0,
                "tau_est": float(joint_torque[ii]) if joint_torque and ii < len(joint_torque) else 0.0,
            }
        )
    return out
