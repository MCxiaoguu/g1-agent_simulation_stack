from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass


class Sensor(ABC):
    """A sensor that can be spawned in Isaac Sim and publishes to ROS2 via OmniGraph."""

    rate_hz: float

    @abstractmethod
    def spawn(self, parent_prim: str, mount_translation: tuple, mount_orientation: tuple):
        """Create the sensor prim in the USD stage under parent_prim."""
        ...

    @abstractmethod
    def get_omnigraph_nodes(self) -> tuple[list, list, list]:
        """Return (create_nodes, connect, set_values) for this sensor's OmniGraph contribution."""
        ...

    def should_publish(self, step_count: int, physics_dt: float) -> bool:
        period_steps = max(1, round(1.0 / (physics_dt * self.rate_hz)))
        return (step_count % period_steps) == 0


@dataclass
class SensorMount:
    """Pairs a sensor with its URDF-derived mount location on the robot."""
    sensor: Sensor
    urdf_base_link: str
    urdf_sensor_link: str
