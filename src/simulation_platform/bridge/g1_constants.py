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
