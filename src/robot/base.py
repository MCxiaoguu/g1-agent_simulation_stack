from __future__ import annotations

from abc import ABC, abstractmethod
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from isaaclab.assets import Articulation
    from isaaclab.assets.articulation import ArticulationCfg
    from sensors.sensor import SensorMount


class Robot(ABC):
    """Base class for all robots. Owns /joint_states + /tf publishing via rclpy.

    Constructed AFTER the scene is spawned and sim.reset() has run —
    receives the live articulation and sim context.
    """

    urdf_path: str

    def __init__(self, articulation: Articulation, sim):
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import JointState

        self._articulation = articulation
        self._sim = sim

        # Snap to default pose and hold
        init_pos = articulation.data.default_joint_pos.clone()
        init_vel = init_pos.new_zeros(init_pos.shape)
        articulation.write_joint_state_to_sim(init_pos, init_vel)
        articulation.set_joint_position_target(init_pos)
        articulation.write_data_to_sim()
        sim.step(render=False)
        articulation.update(sim.get_physics_dt())

        # ROS2 publishers
        if not rclpy.ok():
            rclpy.init()
        self._node: Node = rclpy.create_node("sim_robot")
        self._js_pub = self._node.create_publisher(JointState, "/joint_states", 10)
        self._js_msg = JointState()

    @staticmethod
    @abstractmethod
    def get_articulation_cfg() -> ArticulationCfg:
        """Return the ArticulationCfg for spawning this robot."""
        ...

    @abstractmethod
    def get_sensors(self) -> list[SensorMount]:
        """Return sensors with their URDF-derived mount info."""
        ...

    @abstractmethod
    def start_comms(self):
        """Start robot-specific asynchronous communication (DDS, ROS2 topics, etc.)."""
        ...

    @abstractmethod
    def stop_comms(self):
        """Stop robot-specific communication."""
        ...

    @abstractmethod
    def pre_step(self, dt: float):
        """PHASE 1: Poll commands, write targets to articulation (before sim.step)."""
        ...

    @abstractmethod
    def post_step(self, step_count: int, physics_dt: float, sim_time: float):
        """PHASE 2: Publish state over comms (after sim.step + robot.update). Self-throttled."""
        ...

    def publish_joint_states(self, sim_time: float):
        m = self._js_msg
        m.header.stamp.sec = int(sim_time)
        m.header.stamp.nanosec = int((sim_time - int(sim_time)) * 1e9)
        m.name = list(self._articulation.joint_names)
        m.position = [float(p) for p in self._articulation.data.joint_pos[0].cpu().tolist()]
        m.velocity = [float(v) for v in self._articulation.data.joint_vel[0].cpu().tolist()]
        self._js_pub.publish(m)

    def shutdown(self):
        import rclpy
        self.stop_comms()
        self._node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
