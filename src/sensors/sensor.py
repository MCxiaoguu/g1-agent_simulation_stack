from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass


class Sensor(ABC):
    """A sensor that can be spawned in Isaac Sim and publishes to ROS2 via OmniGraph."""

    rate_hz: float

    @abstractmethod
    def spawn(self, link_prim_path: str):
        """Create the sensor prim as a child of the given link prim (identity transform)."""
        ...

    @abstractmethod
    def get_omnigraph_nodes(self) -> tuple[list, list, list]:
        """Return (create_nodes, connect, set_values) for this sensor's OmniGraph contribution."""
        ...


@dataclass
class SensorMount:
    """Pairs a sensor with the URDF link it's mounted on."""
    sensor: Sensor
    urdf_sensor_link: str
