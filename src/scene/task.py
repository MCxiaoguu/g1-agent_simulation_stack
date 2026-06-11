"""Task base class — subclass to define simulation tasks.

A Task declares:
  - scene_cfg: InteractiveSceneCfg defining objects, ground, lights
  - events_cfg: EventTermCfg-based config for domain randomization
  - robot_start_position: (x, y, z) where the robot spawns
  - compute_rewards(scene, robot): optional, returns named reward tensors
  - check_termination(scene, robot): optional, returns per-env bool tensor
  - reset(scene, env_ids): applies domain randomization events
"""

from __future__ import annotations

import importlib
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    import torch
    from isaaclab.assets import Articulation
    from isaaclab.scene import InteractiveScene


class TaskEnvAdapter:
    """Minimal env-like object that satisfies EventManager's interface."""

    def __init__(self, scene, sim, num_envs: int, device: str):
        self.scene = scene
        self.sim = sim
        self.num_envs = num_envs
        self.device = device


class Task:
    scene_cfg = None
    events_cfg = None
    robot_start_position: tuple[float, float, float] = (0.0, 0.0, 0.0)
    reward_weights: dict[str, float] = {}

    def pre_physics_step(
        self, scene: InteractiveScene, robot: Articulation, dt: float, sim_time: float
    ) -> None:
        """Per-step hook, called after the robot applies its command and before
        write_data_to_sim — the place to apply task-side external wrenches or
        scripted object logic (e.g. a virtual grasp holding a carried object)."""
        return None

    def compute_rewards(
        self, scene: InteractiveScene, robot: Articulation
    ) -> dict[str, torch.Tensor]:
        return {}

    def check_termination(
        self, scene: InteractiveScene, robot: Articulation
    ) -> torch.Tensor | None:
        return None

    def reset(self, scene: InteractiveScene, env_ids: torch.Tensor) -> None:
        if self._event_manager is not None:
            self._event_manager.apply(mode="reset", env_ids=env_ids, global_env_step_count=0)

    def on_sim_start(self, scene: InteractiveScene) -> None:
        if self._event_manager is not None:
            if "startup" in self._event_manager.available_modes:
                self._event_manager.apply(mode="startup")

    def build_event_manager(self, scene: InteractiveScene, sim, num_envs: int, device: str) -> None:
        """Construct the EventManager from events_cfg, binding it to the given scene."""
        from isaaclab.managers import EventManager

        if self.events_cfg is None:
            self._event_manager = None
            return
        adapter = TaskEnvAdapter(scene=scene, sim=sim, num_envs=num_envs, device=device)
        self._event_manager = EventManager(self.events_cfg, adapter)

    def __init__(self):
        self._event_manager = None


def load_task(dotted_path: str) -> Task:
    """Load a Task subclass from a dotted path like 'tasks.pick_red_block.PickRedBlock'."""
    module_path, class_name = dotted_path.rsplit(".", 1)
    module = importlib.import_module(module_path)
    cls = getattr(module, class_name)
    if not (isinstance(cls, type) and issubclass(cls, Task)):
        raise TypeError(f"{dotted_path} is not a Task subclass")
    return cls()
