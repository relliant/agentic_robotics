"""Isaac/HumanoidArena boundary; safe to import before launching Isaac Sim."""

from __future__ import annotations

from .adapter import IsaacArenaAdapter, RgbdSnapshot, RobotObservation
from .launcher import launch_isaac_arena
from .robot_asset import convert_robot_urdf_after_app_launch

_LEGACY_TASK_EXPORTS = frozenset({
    "SOURCE_TASK_ID", "TASK_ID", "finalize_scene_after_spawn", "internal_success_mask",
    "make_sim_cfg", "make_task_cfg", "required_scene_assets", "validate_robot_config",
})


def __getattr__(name: str):
    """Resolve historical box-task exports only when an explicit legacy caller asks."""
    if name in _LEGACY_TASK_EXPORTS:
        from . import task
        return getattr(task, name)
    raise AttributeError(name)


__all__ = [
    "IsaacArenaAdapter", "RgbdSnapshot", "RobotObservation", "convert_robot_urdf_after_app_launch",
    "launch_isaac_arena", *_LEGACY_TASK_EXPORTS,
]
