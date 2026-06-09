"""Unit tests for the Task base class.

These tests validate the Task interface without Isaac Sim running.
They test the structural contract — scene_cfg, events_cfg, robot_start_position,
reward/termination interfaces, and the loader utility.
"""
import pytest
from pathlib import Path
from scene.task import Task, TaskEnvAdapter, load_task


class MinimalTask(Task):
    robot_start_position = (1.0, 2.0, 0.85)


def test_minimal_task_has_defaults():
    t = MinimalTask()
    assert t.robot_start_position == (1.0, 2.0, 0.85)
    assert t.scene_cfg is None
    assert t.events_cfg is None
    assert t.reward_weights == {}


def test_compute_rewards_returns_empty_by_default():
    t = MinimalTask()
    result = t.compute_rewards(scene=None, robot=None)
    assert result == {}


def test_check_termination_returns_none_by_default():
    t = MinimalTask()
    result = t.check_termination(scene=None, robot=None)
    assert result is None


def test_load_task_resolves_valid_path(tmp_path, monkeypatch):
    """Create a temporary task module and verify load_task finds it."""
    task_code = '''
from scene.task import Task

class DummyTask(Task):
    robot_start_position = (9.0, 8.0, 7.0)
'''
    task_file = tmp_path / "dummy_task.py"
    task_file.write_text(task_code)
    monkeypatch.syspath_prepend(str(tmp_path))

    task = load_task("dummy_task.DummyTask")
    assert isinstance(task, Task)
    assert task.robot_start_position == (9.0, 8.0, 7.0)


def test_load_task_raises_on_bad_path():
    with pytest.raises(ModuleNotFoundError):
        load_task("nonexistent.module.Foo")


def test_load_task_raises_on_non_task_class(tmp_path, monkeypatch):
    """Verify TypeError when the resolved class isn't a Task subclass."""
    code = "class NotATask:\n    pass\n"
    (tmp_path / "not_a_task.py").write_text(code)
    monkeypatch.syspath_prepend(str(tmp_path))

    with pytest.raises(TypeError):
        load_task("not_a_task.NotATask")


def test_task_env_adapter_fields():
    adapter = TaskEnvAdapter(scene=None, sim=None, num_envs=4, device="cpu")
    assert adapter.num_envs == 4
    assert adapter.device == "cpu"
    assert adapter.scene is None
    assert adapter.sim is None
